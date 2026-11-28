use std::{fs, path::Path};

use anyhow::{Context, Result, ensure};
use nalgebra::{Isometry3, Matrix3, Matrix4, Quaternion, Translation3, UnitQuaternion, Vector3};

pub type Pose = Isometry3<f64>;

#[derive(Clone)]
pub struct Sample {
    pub timestamp_ms: f64,
    pub pose: Pose,
}

#[derive(Debug)]
pub struct Errors {
    pub matched_frames: usize,
    pub reference_frames: usize,
    pub mean_position_m: f64,
    pub max_position_m: f64,
    pub mean_orientation_deg: f64,
}

pub fn read(path: &Path) -> Result<Vec<Sample>> {
    let data = fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
    parse(data.trim_start_matches('\u{feff}'))
        .with_context(|| format!("parsing {}", path.display()))
}

fn parse(data: &str) -> Result<Vec<Sample>> {
    let mut samples = Vec::new();
    if data
        .lines()
        .find(|line| !line.trim().is_empty())
        .is_some_and(|line| line.contains(','))
    {
        let mut reader = csv::ReaderBuilder::new()
            .has_headers(false)
            .trim(csv::Trim::All)
            .from_reader(data.as_bytes());
        for (index, row) in reader.records().enumerate() {
            let row = row?;
            parse_row(&mut samples, row.iter().collect(), index)?;
        }
    } else {
        for (index, line) in data
            .lines()
            .filter(|line| !line.trim().is_empty())
            .enumerate()
        {
            parse_row(&mut samples, line.split_whitespace().collect(), index)?;
        }
    }
    ensure!(!samples.is_empty(), "trajectory is empty");
    samples.sort_by(|a, b| a.timestamp_ms.total_cmp(&b.timestamp_ms));
    ensure!(
        samples
            .windows(2)
            .all(|s| s[0].timestamp_ms < s[1].timestamp_ms),
        "duplicate timestamp"
    );
    Ok(samples)
}

fn parse_row(samples: &mut Vec<Sample>, fields: Vec<&str>, index: usize) -> Result<()> {
    if index == 0 && fields.len() == 8 && fields.iter().all(|field| field.parse::<f64>().is_err()) {
        return Ok(());
    }
    let number = index + 1;
    ensure!(fields.len() == 8, "row {number} must have eight fields");
    let mut values = [0.0; 8];
    for (value, field) in values.iter_mut().zip(fields) {
        *value = field
            .parse::<f64>()
            .with_context(|| format!("invalid number in row {number}"))?;
        ensure!(value.is_finite(), "nonfinite number in row {number}");
    }
    let [timestamp_ms, x, y, z, qx, qy, qz, qw] = values;
    let scale = qx.abs().max(qy.abs()).max(qz.abs()).max(qw.abs());
    ensure!(scale > 0.0, "zero quaternion in row {number}");
    let orientation = UnitQuaternion::new_normalize(Quaternion::new(qw, qx, qy, qz) / scale);
    samples.push(Sample {
        timestamp_ms,
        pose: Pose::from_parts(Translation3::new(x, y, z), orientation),
    });
    Ok(())
}

/// Match within 1 ms. Hold the previous match through gaps and the first match at the start.
/// Both slices must be ordered by timestamp.
pub fn evaluate(reference: &[Sample], estimate: &[Sample]) -> Result<Errors> {
    ensure!(
        !reference.is_empty() && !estimate.is_empty(),
        "empty trajectory"
    );
    let mut matched = 0;
    let mut held = None;
    let mut poses = Vec::with_capacity(reference.len());
    for sample in reference {
        let right = estimate.partition_point(|v| v.timestamp_ms < sample.timestamp_ms);
        let candidates = [right.saturating_sub(1), right.min(estimate.len() - 1)];
        let distance = |index: usize| (estimate[index].timestamp_ms - sample.timestamp_ms).abs();
        let nearest = if distance(candidates[0]) <= distance(candidates[1]) {
            candidates[0]
        } else {
            candidates[1]
        };
        if distance(nearest) <= 1.0 {
            matched += 1;
            held = Some(nearest);
        }
        poses.push(held);
    }
    let first = poses
        .iter()
        .flatten()
        .next()
        .copied()
        .context("no timestamps match within 1 ms")?;
    let pairs: Vec<_> = reference
        .iter()
        .zip(poses)
        .map(|(r, index)| (&r.pose, &estimate[index.unwrap_or(first)].pose))
        .collect();

    let count = pairs.len() as f64;
    let reference_center = pairs
        .iter()
        .map(|(r, _)| r.translation.vector)
        .sum::<Vector3<_>>()
        / count;
    let estimate_center = pairs
        .iter()
        .map(|(_, e)| e.translation.vector)
        .sum::<Vector3<_>>()
        / count;
    let covariance = pairs
        .iter()
        .map(|(r, e)| {
            (r.translation.vector - reference_center)
                * (e.translation.vector - estimate_center).transpose()
        })
        .sum::<Matrix3<_>>();
    let svd = covariance.svd(true, true);
    let (mut u, vt) = (svd.u.unwrap(), svd.v_t.unwrap());
    if (u * vt).determinant() < 0.0 {
        u.column_mut(2).neg_mut();
    }
    let position_rotation = u * vt;

    // The dominant eigenvector gives the chordal L2 mean of the relative rotations.
    let chordal = pairs
        .iter()
        .map(|(r, e)| {
            let q = (r.rotation * e.rotation.inverse()).into_inner().coords;
            q * q.transpose()
        })
        .sum::<Matrix4<_>>()
        .symmetric_eigen();
    let largest = chordal.eigenvalues.imax();
    let orientation_rotation = UnitQuaternion::new_normalize(Quaternion::from_vector(
        chordal.eigenvectors.column(largest).into_owned(),
    ));
    let mut position_sum = 0.0;
    let mut position_max: f64 = 0.0;
    let mut orientation_sum = 0.0;
    for (r, e) in pairs {
        let position =
            position_rotation * (e.translation.vector - estimate_center) + reference_center;
        let error = (r.translation.vector - position).norm();
        position_sum += error;
        position_max = position_max.max(error);
        orientation_sum += r.rotation.angle_to(&(orientation_rotation * e.rotation));
    }

    Ok(Errors {
        matched_frames: matched,
        reference_frames: reference.len(),
        mean_position_m: position_sum / count,
        max_position_m: position_max,
        mean_orientation_deg: (orientation_sum / count).to_degrees(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn aligns_position_and_orientation_independently_and_holds_gaps() -> Result<()> {
        let reference = parse(
            "timestamp_ms,tx,ty,tz,qx,qy,qz,qw\n0,0,0,0,0,0,0,1\n10,0,0,0,0,0,0,1\n20,1,0,0,0,0,0,1\n30,1,0,0,0,0,0,1\n40,1,1,0,0,0,0,1",
        )?;
        let estimate = parse("40 4 7 2 0 0 -1 -1\n20.5 5 7 2 0 0 1 1\n9.5 5 6 2 0 0 1 1")?;
        let errors = evaluate(&reference, &estimate)?;
        assert_eq!((errors.matched_frames, errors.reference_frames), (3, 5));
        assert!(errors.mean_position_m < 1e-12);
        assert!(errors.mean_orientation_deg < 1e-12);
        Ok(())
    }

    #[test]
    fn rejects_malformed_or_unmatched_data() -> Result<()> {
        assert!(parse("0 0 0 0 0 0 0 0").is_err());
        assert!(parse("0,0,0,0,0,0,0,1\n0,0,0,0,0,0,0,1").is_err());
        assert!(parse("NaN,0,0,0,0,0,0,1").is_err());
        let a = parse("0 0 0 0 0 0 0 1")?;
        let b = parse("2 0 0 0 0 0 0 1")?;
        assert!(evaluate(&a, &b).is_err());
        Ok(())
    }
}
