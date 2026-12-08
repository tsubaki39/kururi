fn main() {
    println!("cargo:rerun-if-changed=../../assets/logo.ico");
    #[cfg(windows)]
    {
        let mut res = winresource::WindowsResource::new();
        res.set_icon("../../assets/logo.ico");
        res.set("ProductName", "Kururi");
        res.set("FileDescription", "Kururi — MMD Motion & Camera Sizing");
        if let Err(err) = res.compile() {
            println!("cargo:warning=failed to embed Windows icon resource: {err}");
        }
    }
}
