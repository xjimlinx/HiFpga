mod assembler;
mod cpu;
mod devices;
mod export;
mod hierarchy_sim;
mod logic;
mod memory_io;
mod model;
mod netlist;
mod project;
mod simulator;
mod ui;

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("HiFPGA 数字逻辑实验台")
            .with_inner_size([1280.0, 780.0])
            .with_min_inner_size([900.0, 600.0]),
        ..Default::default()
    };
    eframe::run_native(
        "HiFPGA",
        options,
        Box::new(|cc| Ok(Box::new(ui::FpgaApp::new(cc)))),
    )
}
