pub(crate) const FILE_NAME: &str = "observations.csv";

/// Pixel measurements from either or both cameras for one observation of a vertex in pointcloud.ply.
#[cfg_attr(feature = "tracking", derive(serde::Serialize))]
#[cfg_attr(feature = "viewer", derive(serde::Deserialize))]
pub(crate) struct LandmarkObservation {
    pub frame_index: usize,
    pub landmark_index: usize,
    pub left_x_px: Option<f32>,
    pub left_y_px: Option<f32>,
    pub right_x_px: Option<f32>,
    pub right_y_px: Option<f32>,
    #[cfg(feature = "tracking")]
    #[cfg_attr(feature = "viewer", serde(skip_deserializing))]
    pub sift: bool,
}

#[cfg(feature = "viewer")]
impl LandmarkObservation {
    pub fn pixel(&self, side: usize) -> Option<[f32; 2]> {
        let (x, y) = if side == 0 {
            (self.left_x_px, self.left_y_px)
        } else {
            (self.right_x_px, self.right_y_px)
        };
        Some([x?, y?])
    }
}
