#[cfg(not(target_arch = "wasm32"))]
fn main() -> Result<(), agg_gui_shell::ShellError> {
    box3d_native::run()
}
#[cfg(target_arch = "wasm32")]
fn main() {}
