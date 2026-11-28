use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=PKG_CONFIG_PATH");
    if cfg!(feature = "tracking") && std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("macos")
    {
        // Resolve Homebrew's versioned OpenCV dylibs when running the built CLI directly.
        if let Ok(result) = Command::new("pkg-config")
            .args(["--variable=libdir", "opencv4"])
            .output()
            && result.status.success()
        {
            let path = String::from_utf8_lossy(&result.stdout);
            println!("cargo:rustc-link-arg=-Wl,-rpath,{}", path.trim());
        }
    }
}
