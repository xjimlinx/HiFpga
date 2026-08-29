use crate::assembler::{AssemblyResult, IsaDefinition, assemble};
use crate::cpu::{CpuStop, HiRisc16};
use crate::devices::{DeviceBus, DeviceModel};
use crate::export::{save_svg, save_system_verilog};
use crate::hierarchy_sim::{HierarchicalSession, WavePoint};
use crate::logic::{Logic4, LogicBus};
use crate::memory_io;
use crate::model::{Circuit, GateKind, NodeId};
use crate::netlist::{CellRef, Direction, HierarchicalNetlist};
use crate::project::{ProjectFile, export_vcd};
use egui::{
    Align2, Color32, FontData, FontDefinitions, FontFamily, FontId, Key, Modifiers, Pos2, Rect,
    Sense, Stroke, StrokeKind, Vec2,
};
use std::{
    collections::{HashMap, HashSet, VecDeque},
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

const UNDO_MAX: usize = 100;
const SAMPLES: usize = 2_000;
const SAMPLE_MS: u64 = 80;
#[derive(Clone, Copy, PartialEq)]
enum Tab {
    Editor,
    Wave,
    Assembly,
    About,
}
#[derive(Clone, Copy, PartialEq)]
enum WaveMode {
    Dynamic,
    Static,
}

fn selection_matches(node: Rect, area: Rect, crossing: bool) -> bool {
    if crossing {
        area.intersects(node)
    } else {
        area.contains(node.min) && area.contains(node.max)
    }
}

pub struct FpgaApp {
    circuit: Circuit,
    tool: GateKind,
    selection_tool: bool,
    selection_drag_start: Option<Pos2>,
    selection_drag_additive: bool,
    tab: Tab,
    wiring: Option<NodeId>,
    selected: HashSet<NodeId>,
    selected_wire: Option<usize>,
    clipboard: Vec<(GateKind, Pos2)>,
    undo: Vec<Circuit>,
    redo: Vec<Circuit>,
    waves: HashMap<NodeId, VecDeque<LogicBus>>,
    static_waves: HashMap<NodeId, VecDeque<LogicBus>>,
    static_duration: f32,
    sample_index: u64,
    last_sample: Instant,
    paused: bool,
    mini_wave: bool,
    wave_mode: WaveMode,
    mini_span_secs: f32,
    wave_span_secs: f32,
    canvas_zoom: f32,
    property_gesture: bool,
    memory_view_address: usize,
    status: String,
    hierarchy_netlist: Option<HierarchicalNetlist>,
    hierarchy_inputs: HashMap<String, String>,
    hierarchy_result: String,
    hierarchy_window: bool,
    hierarchy_limit_ps: u64,
    hierarchy_max_events: usize,
    hierarchy_session: Option<HierarchicalSession>,
    hierarchy_wave_span_ps: u64,
    hierarchy_wave_filter: String,
    hierarchy_view_module: String,
    hierarchy_view_stack: Vec<String>,
    hierarchy_module_to_place: String,
    hierarchy_instance_name: String,
    hierarchy_selected_instance: String,
    hierarchy_undo: Vec<HierarchicalNetlist>,
    hierarchy_redo: Vec<HierarchicalNetlist>,
    hierarchy_net_name: String,
    hierarchy_net_width: u16,
    hierarchy_selected_net: String,
    hierarchy_rename_net: String,
    hierarchy_port_name: String,
    hierarchy_port_direction: Direction,
    hierarchy_port_net: String,
    hierarchy_selected_port: String,
    hierarchy_wire_source_net: String,
    hierarchy_wire_source_width: u16,
    assembly_source: String,
    assembly_listing: String,
    assembly_diagnostics: String,
    assembly_words: Vec<LogicBus>,
    assembly_isa: IsaDefinition,
    cpu: HiRisc16,
    cpu_running: bool,
    cpu_hz: f32,
    cpu_last_tick: Instant,
    cpu_breakpoints: HashSet<u16>,
    cpu_breakpoint_text: String,
    cpu_memory_address: usize,
}

impl FpgaApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        cc.egui_ctx.set_visuals(egui::Visuals::dark());
        let font_ok = install_chinese_font(&cc.egui_ctx);
        let mut c = Circuit::default();
        let a = c.add(GateKind::Input, Pos2::new(100., 180.));
        let b = c.add(GateKind::Input, Pos2::new(100., 330.));
        let g = c.add(GateKind::And, Pos2::new(380., 255.));
        let o = c.add(GateKind::Output, Pos2::new(660., 255.));
        c.connect(a, g, 0).ok();
        c.connect(b, g, 1).ok();
        c.connect(g, o, 0).ok();
        c.allocate().ok();
        c.evaluate();
        Self {
            circuit: c,
            tool: GateKind::And,
            selection_tool: true,
            selection_drag_start: None,
            selection_drag_additive: false,
            tab: Tab::Editor,
            wiring: None,
            selected: HashSet::new(),
            selected_wire: None,
            clipboard: vec![],
            undo: vec![],
            redo: vec![],
            waves: HashMap::new(),
            static_waves: HashMap::new(),
            static_duration: 1000.,
            sample_index: 0,
            last_sample: Instant::now(),
            paused: false,
            mini_wave: true,
            wave_mode: WaveMode::Dynamic,
            mini_span_secs: 12.8,
            wave_span_secs: 12.8,
            canvas_zoom: 1.,
            property_gesture: false,
            memory_view_address: 0,
            status: if font_ok {
                "示例电路已加载。Ctrl+Z 撤销，Ctrl+Y 重做。"
            } else {
                "未找到中文字体"
            }
            .into(),
            hierarchy_netlist: None,
            hierarchy_inputs: HashMap::new(),
            hierarchy_result: String::new(),
            hierarchy_window: false,
            hierarchy_limit_ps: 1_000_000,
            hierarchy_max_events: 100_000,
            hierarchy_session: None,
            hierarchy_wave_span_ps: 1_000,
            hierarchy_wave_filter: String::new(),
            hierarchy_view_module: String::new(),
            hierarchy_view_stack: Vec::new(),
            hierarchy_module_to_place: String::new(),
            hierarchy_instance_name: "u_module".into(),
            hierarchy_selected_instance: String::new(),
            hierarchy_undo: Vec::new(),
            hierarchy_redo: Vec::new(),
            hierarchy_net_name: "net".into(),
            hierarchy_net_width: 8,
            hierarchy_selected_net: String::new(),
            hierarchy_rename_net: String::new(),
            hierarchy_port_name: "PORT".into(),
            hierarchy_port_direction: Direction::Input,
            hierarchy_port_net: String::new(),
            hierarchy_selected_port: String::new(),
            hierarchy_wire_source_net: String::new(),
            hierarchy_wire_source_width: 1,
            assembly_source: "; HiRISC-16 SoC 示例：显示 Hi，点亮 GPIO，再执行倒计时\n.org 0\n    LDI R1, 72\n    ST R1, 0xF0\n    LDI R1, 105\n    ST R1, 0xF1\n    LDI R1, -1\n    ST R1, 0xE1\n    LDI R1, 15\n    ST R1, 0xE0\n    LDI R1, 10\n    LDI R2, 1\nloop:\n    SUB R1, R2\n    JZ R1, done\n    JMP loop\ndone:\n    HALT\n".into(),
            assembly_listing: String::new(),
            assembly_diagnostics: "尚未汇编".into(),
            assembly_words: Vec::new(),
            assembly_isa: IsaDefinition::hirisc16(),
            cpu: HiRisc16::default(),
            cpu_running: false,
            cpu_hz: 10.,
            cpu_last_tick: Instant::now(),
            cpu_breakpoints: HashSet::new(),
            cpu_breakpoint_text: String::new(),
            cpu_memory_address: 0,
        }
    }
    fn save_project(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("保存 HiFPGA 工程")
            .add_filter("HiFPGA 工程", &["hifpga", "json"])
            .set_file_name("circuit.hifpga")
            .save_file()
        {
            self.status = ProjectFile::new(&self.circuit)
                .save(&path)
                .map(|_| format!("工程已保存：{}", path.display()))
                .unwrap_or_else(|e| e)
        }
    }
    fn load_alu_example(&mut self) {
        match Circuit::alu_example() {
            Ok(circuit) => {
                self.save_undo();
                self.circuit = circuit;
                self.selected.clear();
                self.selected_wire = None;
                self.wiring = None;
                self.selection_tool = true;
                self.selection_drag_start = None;
                self.waves.clear();
                self.static_waves.clear();
                self.tab = Tab::Editor;
                self.status =
                    "已加载 4 位最简 ALU：OP=0 选择 AND，OP=1 选择 XOR；可 Ctrl+Z 恢复".into();
            }
            Err(error) => self.status = format!("ALU 样例加载失败：{error}"),
        }
    }
    fn export_selected_module(&mut self) {
        if self.selected.is_empty() {
            self.status = "请先选择要创建模块的元件".into();
            return;
        }
        if let Some(path) = rfd::FileDialog::new()
            .set_title("将选中电路导出为可复用模块")
            .add_filter("HiFPGA 层次模块", &["json"])
            .set_file_name("selected_module.hnet.json")
            .save_file()
        {
            let raw_name = path
                .file_stem()
                .and_then(|name| name.to_str())
                .unwrap_or("selected_module")
                .trim_end_matches(".hnet");
            self.status =
                HierarchicalNetlist::from_selection(&self.circuit, &self.selected, raw_name)
                    .and_then(|document| document.save(&path))
                    .map(|_| format!("已导出可复用模块：{}", path.display()))
                    .unwrap_or_else(|error| error)
        }
    }
    fn open_project(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("打开 HiFPGA 工程")
            .add_filter("HiFPGA 工程", &["hifpga", "json"])
            .pick_file()
        {
            match ProjectFile::load(&path) {
                Ok(project) => {
                    self.save_undo();
                    self.circuit = project.circuit;
                    self.selected.clear();
                    self.selected_wire = None;
                    self.wiring = None;
                    self.waves.clear();
                    self.static_waves.clear();
                    self.status = format!("工程已打开：{}", path.display())
                }
                Err(e) => self.status = e,
            }
        }
    }
    fn export_wave_vcd(&mut self) {
        let source = if self.wave_mode == WaveMode::Static && !self.static_waves.is_empty() {
            &self.static_waves
        } else {
            &self.waves
        };
        let step = if self.wave_mode == WaveMode::Static && (self.static_duration > 0.) {
            (self.static_duration * 1000. / (SAMPLES - 1) as f32)
                .round()
                .max(1.) as u64
        } else {
            SAMPLE_MS
        };
        if let Some(path) = rfd::FileDialog::new()
            .set_title("导出 VCD 波形")
            .add_filter("Value Change Dump", &["vcd"])
            .set_file_name("waveform.vcd")
            .save_file()
        {
            self.status = export_vcd(&path, &self.circuit, source, step)
                .map(|_| format!("VCD 已导出：{}", path.display()))
                .unwrap_or_else(|e| e)
        }
    }
    fn export_sv(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("导出 SystemVerilog")
            .add_filter("SystemVerilog", &["sv"])
            .set_file_name("hifpga_top.sv")
            .save_file()
        {
            self.status = save_system_verilog(&path, &self.circuit)
                .map(|_| format!("SystemVerilog 已导出：{}", path.display()))
                .unwrap_or_else(|e| e)
        }
    }
    fn export_svg(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("导出 SVG 电路图")
            .add_filter("SVG 矢量图", &["svg"])
            .set_file_name("circuit.svg")
            .save_file()
        {
            self.status = save_svg(&path, &self.circuit)
                .map(|_| format!("SVG 已导出：{}", path.display()))
                .unwrap_or_else(|e| e)
        }
    }
    fn export_hierarchical_netlist(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("导出层次化 JSON 网表")
            .add_filter("HiFPGA 层次网表", &["json"])
            .set_file_name("circuit.hnet.json")
            .save_file()
        {
            self.status = HierarchicalNetlist::from_circuit(&self.circuit)
                .save(&path)
                .map(|_| format!("层次化网表已导出：{}", path.display()))
                .unwrap_or_else(|e| e)
        }
    }
    fn validate_hierarchical_netlist(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("验证层次化 JSON 网表")
            .add_filter("HiFPGA 层次网表", &["json"])
            .pick_file()
        {
            self.status = HierarchicalNetlist::load(&path)
                .map(|netlist| {
                    format!(
                        "网表有效：顶层 {}，{} 个模块",
                        netlist.top,
                        netlist.modules.len()
                    )
                })
                .unwrap_or_else(|e| e)
        }
    }
    fn open_hierarchy_simulator(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("打开层次网表进行仿真")
            .add_filter("HiFPGA 层次网表", &["json"])
            .pick_file()
        {
            match HierarchicalNetlist::load(&path) {
                Ok(netlist) => match netlist.compile_session() {
                    Ok(session) => {
                        self.hierarchy_inputs.clear();
                        if let Some(top) = netlist.modules.iter().find(|m| m.name == netlist.top) {
                            for port in top.ports.iter().filter(|p| {
                                matches!(p.direction, Direction::Input | Direction::Inout)
                            }) {
                                self.hierarchy_inputs.insert(port.name.clone(), "0".into());
                            }
                        }
                        self.hierarchy_view_module = netlist.top.clone();
                        self.hierarchy_module_to_place = netlist
                            .modules
                            .iter()
                            .find(|module| module.name != netlist.top)
                            .map(|module| module.name.clone())
                            .unwrap_or_default();
                        self.hierarchy_view_stack.clear();
                        self.hierarchy_undo.clear();
                        self.hierarchy_redo.clear();
                        self.hierarchy_selected_instance.clear();
                        self.hierarchy_netlist = Some(netlist);
                        self.hierarchy_session = Some(session);
                        self.hierarchy_result.clear();
                        self.hierarchy_window = true;
                        self.status = format!("层次网表仿真器已打开：{}", path.display())
                    }
                    Err(e) => self.status = e,
                },
                Err(e) => self.status = e,
            }
        }
    }
    fn draw_hierarchy_trace(
        ui: &mut egui::Ui,
        name: &str,
        points: &[WavePoint],
        start: u64,
        end: u64,
    ) {
        let width = ui.available_width().max(390.);
        let (resp, p) = ui.allocate_painter(Vec2::new(width, 58.), Sense::hover());
        let r = resp.rect;
        p.rect_filled(r, 3., Color32::from_gray(24));
        let plot = Rect::from_min_max(
            Pos2::new(r.left() + 145., r.top() + 5.),
            Pos2::new(r.right() - 7., r.bottom() - 17.),
        );
        let latest = points
            .last()
            .map(|point| point.value.display_value())
            .unwrap_or_else(|| "Z".into());
        p.text(
            Pos2::new(r.left() + 6., r.center().y - 4.),
            Align2::LEFT_CENTER,
            format!("{name}\n{latest}"),
            FontId::monospace(10.),
            Color32::LIGHT_GRAY,
        );
        let span = end.saturating_sub(start).max(1);
        let x = |time: u64| {
            plot.left() + plot.width() * (time.saturating_sub(start) as f64 / span as f64) as f32
        };
        for tick in 0..=4 {
            let time = start + span * tick / 4;
            let px = x(time);
            p.line_segment(
                [Pos2::new(px, plot.top()), Pos2::new(px, plot.bottom() + 3.)],
                Stroke::new(1.0_f32, Color32::from_gray(48)),
            );
            p.text(
                Pos2::new(px, plot.bottom() + 4.),
                Align2::CENTER_TOP,
                format!("{time}ps"),
                FontId::monospace(8.),
                Color32::GRAY,
            );
        }
        if points.is_empty() {
            return;
        }
        let mut value = points
            .iter()
            .rev()
            .find(|point| point.time_ps <= start)
            .map(|point| point.value.clone())
            .unwrap_or_else(|| points[0].value.clone());
        let mut cursor = start;
        let mut intervals: Vec<(u64, u64, LogicBus)> = Vec::new();
        for point in points
            .iter()
            .filter(|point| point.time_ps > start && point.time_ps <= end)
        {
            intervals.push((cursor, point.time_ps, value));
            cursor = point.time_ps;
            value = point.value.clone();
        }
        intervals.push((cursor, end, value));
        if points[0].value.width() == 1 {
            let level = |v| match v {
                Logic4::One => plot.top() + 5.,
                Logic4::Zero => plot.bottom() - 5.,
                Logic4::X => plot.center().y - 3.,
                Logic4::Z => plot.center().y + 5.,
            };
            for (index, (from, to, value)) in intervals.iter().enumerate() {
                let logic = value.bit(0);
                let color = match logic {
                    Logic4::One | Logic4::Zero => Color32::from_rgb(90, 220, 145),
                    Logic4::X => Color32::from_rgb(255, 90, 180),
                    Logic4::Z => Color32::GRAY,
                };
                p.line_segment(
                    [
                        Pos2::new(x(*from), level(logic)),
                        Pos2::new(x(*to), level(logic)),
                    ],
                    Stroke::new(2.0_f32, color),
                );
                if index + 1 < intervals.len() {
                    let next = intervals[index + 1].2.bit(0);
                    p.line_segment(
                        [
                            Pos2::new(x(*to), level(logic)),
                            Pos2::new(x(*to), level(next)),
                        ],
                        Stroke::new(1.0_f32, color),
                    );
                }
            }
        } else {
            for (from, to, value) in intervals {
                let color = if value.0.contains(&Logic4::X) {
                    Color32::from_rgb(255, 90, 180)
                } else if value.0.iter().all(|bit| *bit == Logic4::Z) {
                    Color32::GRAY
                } else {
                    Color32::from_rgb(90, 180, 255)
                };
                let x1 = x(from);
                let x2 = x(to);
                p.rect_stroke(
                    Rect::from_min_max(
                        Pos2::new(x1, plot.top() + 6.),
                        Pos2::new(x2, plot.bottom() - 6.),
                    ),
                    2.,
                    Stroke::new(1.0_f32, color),
                    StrokeKind::Inside,
                );
                if x2 - x1 > 35. {
                    p.text(
                        Pos2::new((x1 + x2) / 2., plot.center().y),
                        Align2::CENTER_CENTER,
                        value.display_value(),
                        FontId::monospace(9.),
                        color,
                    );
                }
            }
        }
    }
    fn hierarchy_simulator_window(&mut self, ctx: &egui::Context) {
        if !self.hierarchy_window {
            return;
        }
        let mut open = true;
        egui::Window::new("层次网表事件仿真器")
            .open(&mut open)
            .default_width(430.)
            .show(ctx, |ui| {
                let Some(netlist) = self.hierarchy_netlist.as_ref() else {
                    ui.label("尚未加载网表");
                    return;
                };
                ui.label(format!(
                    "顶层：{}　模块：{}　当前：{} ps",
                    netlist.top,
                    netlist.modules.len(),
                    self.hierarchy_session
                        .as_ref()
                        .map(HierarchicalSession::time)
                        .unwrap_or(0)
                ));
                let top = netlist
                    .modules
                    .iter()
                    .find(|m| m.name == netlist.top)
                    .unwrap();
                ui.separator();
                ui.label("顶层输入（支持 0x、0b、十进制和 X/Z）");
                for port in top
                    .ports
                    .iter()
                    .filter(|p| matches!(p.direction, Direction::Input | Direction::Inout))
                {
                    ui.horizontal(|ui| {
                        ui.monospace(format!("{} [{} bit]", port.name, port.width));
                        ui.text_edit_singleline(
                            self.hierarchy_inputs
                                .entry(port.name.clone())
                                .or_insert_with(|| "0".into()),
                        );
                    });
                }
                ui.horizontal(|ui| {
                    ui.add(
                        egui::DragValue::new(&mut self.hierarchy_limit_ps)
                            .range(0..=u64::MAX)
                            .suffix(" ps")
                            .prefix("推进至 "),
                    );
                    ui.add(
                        egui::DragValue::new(&mut self.hierarchy_max_events)
                            .range(1..=10_000_000)
                            .prefix("事件上限 "),
                    );
                });
                ui.horizontal(|ui| {
                    if ui.button("▶ 推进会话").clicked() {
                        let mut inputs = HashMap::new();
                        let mut error = None;
                        for port in top
                            .ports
                            .iter()
                            .filter(|p| matches!(p.direction, Direction::Input | Direction::Inout))
                        {
                            let text = &self.hierarchy_inputs[&port.name];
                            match LogicBus::parse(text, port.width as usize) {
                                Ok(value) => {
                                    inputs.insert(port.name.clone(), value);
                                }
                                Err(e) => {
                                    error = Some(format!("输入 {}：{e}", port.name));
                                    break;
                                }
                            }
                        }
                        self.hierarchy_result = if let Some(e) = error {
                            e
                        } else {
                            match self.hierarchy_session.as_mut().unwrap().advance_to(
                                self.hierarchy_limit_ps,
                                &inputs,
                                self.hierarchy_max_events,
                            ) {
                                Ok(result) => {
                                    let mut lines = vec![format!(
                                        "本次处理 {} 个事件；会话状态已保留",
                                        result.processed_events
                                    )];
                                    for port in top.ports.iter().filter(|p| {
                                        matches!(p.direction, Direction::Output | Direction::Inout)
                                    }) {
                                        lines.push(format!(
                                            "{} = {}",
                                            port.name,
                                            result.outputs[&port.name].display_value()
                                        ));
                                    }
                                    lines.join("\n")
                                }
                                Err(e) => e,
                            }
                        };
                    }
                    if ui.button("↺ 重置到 0 ps").clicked() {
                        match netlist.compile_session() {
                            Ok(session) => {
                                self.hierarchy_session = Some(session);
                                self.hierarchy_limit_ps = 0;
                                self.hierarchy_result = "会话已重置；所有时序状态恢复初值。".into()
                            }
                            Err(e) => self.hierarchy_result = e,
                        }
                    }
                });
                ui.separator();
                ui.monospace(if self.hierarchy_result.is_empty() {
                    "填写输入后推进；再次推进不会丢失触发器状态。"
                } else {
                    &self.hierarchy_result
                });
            });
        self.hierarchy_window = open;
    }
    fn hierarchy_structure_window(&mut self, ctx: &egui::Context) {
        if !self.hierarchy_window {
            return;
        }
        let Some(netlist) = self.hierarchy_netlist.clone() else {
            return;
        };
        if self.hierarchy_view_module.is_empty() {
            self.hierarchy_view_module = netlist.top.clone()
        }
        egui::Window::new("层次结构查看器")
            .default_pos(Pos2::new(210., 80.))
            .default_size(Vec2::new(820., 560.))
            .resizable(true)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(
                            !self.hierarchy_view_stack.is_empty(),
                            egui::Button::new("← 返回上层"),
                        )
                        .clicked()
                        && let Some(module) = self.hierarchy_view_stack.pop() {
                            self.hierarchy_view_module = module
                        }
                    ui.label("模块");
                    egui::ComboBox::from_id_salt("hierarchy_module_picker")
                        .selected_text(&self.hierarchy_view_module)
                        .show_ui(ui, |ui| {
                            for module in &netlist.modules {
                                if ui
                                    .selectable_value(
                                        &mut self.hierarchy_view_module,
                                        module.name.clone(),
                                        &module.name,
                                    )
                                    .clicked()
                                {
                                    self.hierarchy_view_stack.clear()
                                }
                            }
                        });
                    ui.separator();
                    ui.monospace(if self.hierarchy_view_stack.is_empty() {
                        self.hierarchy_view_module.clone()
                    } else {
                        format!(
                            "{} → {}",
                            self.hierarchy_view_stack.join(" → "),
                            self.hierarchy_view_module
                        )
                    });
                });
                ui.small(
                    "点击输出引脚或左侧模块输入选择网络，再点击输入引脚/右侧模块输出连线；右键引脚断开；双击蓝色实例下钻。",
                );
                ui.separator();
                let Some(module) = netlist
                    .modules
                    .iter()
                    .find(|module| module.name == self.hierarchy_view_module)
                    .cloned()
                else {
                    ui.label("模块不存在");
                    return;
                };
                let canvas_height =
                    (module.instances.len().div_ceil(2) as f32 * 145. + 150.).max(390.);
                egui::ScrollArea::both().show(ui, |ui| {
                    let (resp, p) =
                        ui.allocate_painter(Vec2::new(820., canvas_height), Sense::hover());
                    let area = resp.rect;
                    let inputs: Vec<_> = module
                        .ports
                        .iter()
                        .filter(|port| {
                            matches!(port.direction, Direction::Input | Direction::Inout)
                        })
                        .collect();
                    let outputs: Vec<_> = module
                        .ports
                        .iter()
                        .filter(|port| matches!(port.direction, Direction::Output))
                        .collect();
                    let mut endpoints: HashMap<String, Vec<Pos2>> = HashMap::new();
                    let mut port_layout = Vec::new();
                    for (index, port) in inputs.iter().enumerate() {
                        let pos =
                            Pos2::new(area.left() + 55., area.top() + 70. + index as f32 * 42.);
                        endpoints
                            .entry(port.net.clone())
                            .or_default()
                            .push(Pos2::new(pos.x + 50., pos.y));
                        port_layout.push(((*port).clone(), pos, true));
                    }
                    for (index, port) in outputs.iter().enumerate() {
                        let pos =
                            Pos2::new(area.right() - 55., area.top() + 70. + index as f32 * 42.);
                        endpoints
                            .entry(port.net.clone())
                            .or_default()
                            .push(Pos2::new(pos.x - 50., pos.y));
                        port_layout.push(((*port).clone(), pos, false));
                    }
                    let mut instance_layout = Vec::new();
                    for (index, instance) in module.instances.iter().enumerate() {
                        let col = index % 2;
                        let row = index / 2;
                        let x = area.left() + 175. + col as f32 * 320.;
                        let y = area.top() + 45. + row as f32 * 145.;
                        let height = (instance.connections.len() as f32 * 19. + 34.).max(72.);
                        let rect = Rect::from_min_size(Pos2::new(x, y), Vec2::new(215., height));
                        let mut pins = Vec::new();
                        let mut left_index = 0;
                        let mut right_index = 0;
                        for connection in &instance.connections {
                            let is_left =
                                matches!(connection.direction, Direction::Input | Direction::Inout);
                            let pin_index = if is_left {
                                let current = left_index;
                                left_index += 1;
                                current
                            } else {
                                let current = right_index;
                                right_index += 1;
                                current
                            };
                            let pos = Pos2::new(
                                if is_left { rect.left() } else { rect.right() },
                                rect.top() + 31. + pin_index as f32 * 19.,
                            );
                            endpoints
                                .entry(connection.net.clone())
                                .or_default()
                                .push(pos);
                            pins.push((connection.clone(), pos, is_left));
                        }
                        instance_layout.push((instance.clone(), rect, pins));
                    }
                    let widths: HashMap<_, _> = module
                        .nets
                        .iter()
                        .map(|net| (net.name.clone(), net.width))
                        .collect();
                    for (net, points) in &endpoints {
                        if points.is_empty() {
                            continue;
                        }
                        let spine =
                            points.iter().map(|point| point.x).sum::<f32>() / points.len() as f32;
                        let min_y = points
                            .iter()
                            .map(|point| point.y)
                            .fold(f32::INFINITY, f32::min);
                        let max_y = points
                            .iter()
                            .map(|point| point.y)
                            .fold(f32::NEG_INFINITY, f32::max);
                        let width = *widths.get(net).unwrap_or(&1);
                        let selected = *net == self.hierarchy_wire_source_net;
                        let color = if selected {
                            Color32::YELLOW
                        } else if width > 1 {
                            Color32::from_rgb(80, 170, 245)
                        } else {
                            Color32::from_rgb(105, 185, 135)
                        };
                        p.line_segment(
                            [Pos2::new(spine, min_y), Pos2::new(spine, max_y)],
                            Stroke::new(
                                if selected {
                                    4.5_f32
                                } else if width > 1 {
                                    3.0_f32
                                } else {
                                    1.5_f32
                                },
                                color,
                            ),
                        );
                        for point in points {
                            p.line_segment(
                                [*point, Pos2::new(spine, point.y)],
                                Stroke::new(
                                    if selected {
                                        4.5_f32
                                    } else if width > 1 {
                                        3.0_f32
                                    } else {
                                        1.5_f32
                                    },
                                    color,
                                ),
                            );
                            p.circle_filled(*point, 3.5, color);
                        }
                        p.text(
                            Pos2::new(spine + 4., min_y - 3.),
                            Align2::LEFT_BOTTOM,
                            format!("{net} /{width}"),
                            FontId::monospace(9.),
                            color,
                        );
                    }
                    let mut requested_port_rebind = None;
                    for (port, pos, is_input) in port_layout {
                        let rect = Rect::from_center_size(pos, Vec2::new(100., 28.));
                        p.rect_filled(rect, 4., Color32::from_rgb(43, 62, 78));
                        p.rect_stroke(
                            rect,
                            4.,
                            Stroke::new(1.5_f32, Color32::from_rgb(100, 185, 245)),
                            StrokeKind::Inside,
                        );
                        p.text(
                            rect.center(),
                            Align2::CENTER_CENTER,
                            format!("{} [{}]", port.name, port.width),
                            FontId::proportional(10.),
                            Color32::WHITE,
                        );
                        p.circle_filled(
                            Pos2::new(
                                if is_input { rect.right() } else { rect.left() },
                                rect.center().y,
                            ),
                            4.,
                            Color32::from_rgb(100, 185, 245),
                        );
                        let anchor = Pos2::new(
                            if is_input { rect.right() } else { rect.left() },
                            rect.center().y,
                        );
                        let response = ui.interact(
                            Rect::from_center_size(anchor, Vec2::splat(18.)),
                            egui::Id::new(("hierarchy_port_pin", &module.name, &port.name)),
                            Sense::click(),
                        );
                        if response.clicked() {
                            if is_input {
                                self.hierarchy_wire_source_net = port.net.clone();
                                self.hierarchy_wire_source_width = port.width;
                                self.status = format!("已选择网络 {} [{} bit]", port.net, port.width);
                            } else if !self.hierarchy_wire_source_net.is_empty() {
                                if self.hierarchy_wire_source_width == port.width {
                                    requested_port_rebind = Some((
                                        port.name.clone(),
                                        self.hierarchy_wire_source_net.clone(),
                                    ));
                                } else {
                                    self.status = format!(
                                        "位宽不匹配：所选网络 {} bit，端口 {} bit",
                                        self.hierarchy_wire_source_width, port.width
                                    );
                                }
                            }
                        }
                    }
                    let mut descend = None;
                    let mut requested_pin_rebind = None;
                    let mut requested_disconnect = None;
                    for (instance, rect, pins) in instance_layout {
                        let child = matches!(instance.cell, CellRef::Module { .. });
                        p.rect_filled(
                            rect,
                            6.,
                            if child {
                                Color32::from_rgb(34, 73, 112)
                            } else {
                                Color32::from_rgb(52, 56, 65)
                            },
                        );
                        p.rect_stroke(
                            rect,
                            6.,
                            Stroke::new(
                                2.0_f32,
                                if child {
                                    Color32::from_rgb(80, 170, 255)
                                } else {
                                    Color32::GRAY
                                },
                            ),
                            StrokeKind::Inside,
                        );
                        let cell_name = match &instance.cell {
                            CellRef::Module { name } => format!("模块 {name}"),
                            CellRef::Primitive { name, .. } => name.clone(),
                        };
                        p.text(
                            Pos2::new(rect.center().x, rect.top() + 15.),
                            Align2::CENTER_CENTER,
                            format!("{} : {}", instance.name, cell_name),
                            FontId::proportional(11.),
                            Color32::WHITE,
                        );
                        for (connection, pos, is_left) in pins {
                            p.text(
                                pos + Vec2::new(if is_left { 7. } else { -7. }, 0.),
                                if is_left {
                                    Align2::LEFT_CENTER
                                } else {
                                    Align2::RIGHT_CENTER
                                },
                                format!("{} [{}]", connection.pin, connection.width),
                                FontId::monospace(9.),
                                Color32::LIGHT_GRAY,
                            );
                            let response = ui.interact(
                                Rect::from_center_size(pos, Vec2::splat(16.)),
                                egui::Id::new((
                                    "hierarchy_instance_pin",
                                    &module.name,
                                    &instance.name,
                                    &connection.pin,
                                )),
                                Sense::click(),
                            );
                            if response.clicked() {
                                if is_left {
                                    if self.hierarchy_wire_source_net.is_empty()
                                        && connection.direction == Direction::Inout
                                    {
                                        self.hierarchy_wire_source_net = connection.net.clone();
                                        self.hierarchy_wire_source_width = connection.width;
                                        self.status = format!(
                                            "已选择双向引脚 {}.{} 的网络 {} [{} bit]",
                                            instance.name,
                                            connection.pin,
                                            connection.net,
                                            connection.width
                                        );
                                    } else if !self.hierarchy_wire_source_net.is_empty() {
                                        if self.hierarchy_wire_source_width == connection.width {
                                            requested_pin_rebind = Some((
                                                instance.name.clone(),
                                                connection.pin.clone(),
                                                self.hierarchy_wire_source_net.clone(),
                                            ));
                                        } else {
                                            self.status = format!(
                                                "位宽不匹配：所选网络 {} bit，引脚 {} bit",
                                                self.hierarchy_wire_source_width, connection.width
                                            );
                                        }
                                    }
                                } else {
                                    self.hierarchy_wire_source_net = connection.net.clone();
                                    self.hierarchy_wire_source_width = connection.width;
                                    self.status = format!(
                                        "已选择 {}.{} 的网络 {} [{} bit]",
                                        instance.name,
                                        connection.pin,
                                        connection.net,
                                        connection.width
                                    );
                                }
                            }
                            if response.secondary_clicked() {
                                requested_disconnect =
                                    Some((instance.name.clone(), connection.pin.clone()));
                            }
                        }
                        let response = ui.interact(
                            rect,
                            egui::Id::new(("hierarchy_instance", &module.name, &instance.name)),
                            Sense::click(),
                        );
                        if response.clicked() {
                            self.hierarchy_selected_instance = instance.name.clone()
                        }
                        if child && response.double_clicked()
                            && let CellRef::Module { name } = &instance.cell {
                                descend = Some(name.clone())
                            }
                        if child {
                            response.on_hover_text("双击进入模块");
                        }
                    }
                    if let Some((instance, pin, net)) = requested_pin_rebind {
                        self.rebind_hierarchy_pin(&instance, &pin, &net);
                        self.hierarchy_wire_source_net.clear();
                    }
                    if let Some((instance, pin)) = requested_disconnect {
                        self.disconnect_hierarchy_pin(&instance, &pin);
                        self.hierarchy_wire_source_net.clear();
                    }
                    if let Some((port, net)) = requested_port_rebind {
                        self.rebind_hierarchy_port(&port, &net);
                        self.hierarchy_wire_source_net.clear();
                    }
                    if let Some(child) = descend {
                        self.hierarchy_view_stack
                            .push(self.hierarchy_view_module.clone());
                        self.hierarchy_view_module = child;
                    }
                });
            });
    }
    fn commit_hierarchy(&mut self, candidate: HierarchicalNetlist, message: String) {
        match candidate.compile_session() {
            Ok(session) => {
                if let Some(current) = self.hierarchy_netlist.take() {
                    self.hierarchy_undo.push(current);
                    if self.hierarchy_undo.len() > UNDO_MAX {
                        self.hierarchy_undo.remove(0);
                    }
                }
                self.hierarchy_redo.clear();
                self.hierarchy_netlist = Some(candidate);
                self.hierarchy_session = Some(session);
                self.hierarchy_limit_ps = 0;
                self.hierarchy_result = "结构已修改；仿真会话已重置到 0 ps。".into();
                self.status = message
            }
            Err(error) => self.status = error,
        }
    }
    fn import_hierarchy_library(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .set_title("导入 HiFPGA 模块库")
            .add_filter("HiFPGA 层次模块", &["json"])
            .pick_file()
        else {
            return;
        };
        let library = match HierarchicalNetlist::load(&path) {
            Ok(library) => library,
            Err(error) => {
                self.status = error;
                return;
            }
        };
        let Some(mut candidate) = self.hierarchy_netlist.clone() else {
            return;
        };
        match candidate.import_library(&library) {
            Ok(imported) => {
                self.hierarchy_module_to_place = imported.clone();
                self.commit_hierarchy(candidate, format!("已导入模块库；可放置模块 {imported}"))
            }
            Err(error) => self.status = error,
        }
    }
    fn place_hierarchy_instance(&mut self) {
        let Some(mut candidate) = self.hierarchy_netlist.clone() else {
            return;
        };
        match candidate.instantiate(
            &self.hierarchy_view_module,
            &self.hierarchy_module_to_place,
            &self.hierarchy_instance_name,
        ) {
            Ok(instance) => {
                self.hierarchy_selected_instance = instance.clone();
                self.commit_hierarchy(
                    candidate,
                    format!("已在 {} 中放置实例 {instance}", self.hierarchy_view_module),
                )
            }
            Err(error) => self.status = error,
        }
    }
    fn rebind_hierarchy_pin(&mut self, instance: &str, pin: &str, net: &str) {
        let Some(mut candidate) = self.hierarchy_netlist.clone() else {
            return;
        };
        match candidate.rebind(&self.hierarchy_view_module, instance, pin, net) {
            Ok(()) => self.commit_hierarchy(candidate, format!("已连接 {instance}.{pin} → {net}")),
            Err(error) => self.status = error,
        }
    }
    fn disconnect_hierarchy_pin(&mut self, instance: &str, pin: &str) {
        let Some(mut candidate) = self.hierarchy_netlist.clone() else {
            return;
        };
        match candidate.disconnect_pin(&self.hierarchy_view_module, instance, pin) {
            Ok(net) => self.commit_hierarchy(
                candidate,
                format!("已断开 {instance}.{pin}，新建独立网络 {net}"),
            ),
            Err(error) => self.status = error,
        }
    }
    fn rebind_hierarchy_port(&mut self, port: &str, net: &str) {
        let Some(mut candidate) = self.hierarchy_netlist.clone() else {
            return;
        };
        match candidate.rebind_port(&self.hierarchy_view_module, port, net) {
            Ok(()) => self.commit_hierarchy(candidate, format!("已连接端口 {port} → {net}")),
            Err(error) => self.status = error,
        }
    }
    fn undo_hierarchy(&mut self) {
        let Some(previous) = self.hierarchy_undo.pop() else {
            return;
        };
        if let Some(current) = self.hierarchy_netlist.replace(previous) {
            self.hierarchy_redo.push(current)
        }
        if let Some(document) = self.hierarchy_netlist.as_ref() {
            match document.compile_session() {
                Ok(session) => {
                    self.hierarchy_session = Some(session);
                    self.hierarchy_limit_ps = 0;
                    self.hierarchy_result = "已撤销层次结构修改；会话重置到 0 ps。".into();
                    self.status = "已撤销层次结构修改".into()
                }
                Err(error) => self.status = error,
            }
        }
    }
    fn redo_hierarchy(&mut self) {
        let Some(next) = self.hierarchy_redo.pop() else {
            return;
        };
        if let Some(current) = self.hierarchy_netlist.replace(next) {
            self.hierarchy_undo.push(current)
        }
        if let Some(document) = self.hierarchy_netlist.as_ref() {
            match document.compile_session() {
                Ok(session) => {
                    self.hierarchy_session = Some(session);
                    self.hierarchy_limit_ps = 0;
                    self.hierarchy_result = "已重做层次结构修改；会话重置到 0 ps。".into();
                    self.status = "已重做层次结构修改".into()
                }
                Err(error) => self.status = error,
            }
        }
    }
    fn save_hierarchy_document(&mut self) {
        let Some(document) = self.hierarchy_netlist.as_ref() else {
            return;
        };
        if let Some(path) = rfd::FileDialog::new()
            .set_title("保存层次工程")
            .add_filter("HiFPGA 层次网表", &["json"])
            .set_file_name("hierarchy.hnet.json")
            .save_file()
        {
            self.status = document
                .save(&path)
                .map(|_| format!("层次工程已保存：{}", path.display()))
                .unwrap_or_else(|error| error)
        }
    }
    fn hierarchy_edit_window(&mut self, ctx: &egui::Context) {
        if !self.hierarchy_window {
            return;
        }
        let Some(document) = self.hierarchy_netlist.clone() else {
            return;
        };
        egui::Window::new("层次模块编辑")
            .default_pos(Pos2::new(20., 90.))
            .default_width(330.)
            .resizable(true)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(!self.hierarchy_undo.is_empty(), egui::Button::new("↶ 撤销"))
                        .clicked()
                    {
                        self.undo_hierarchy()
                    }
                    if ui
                        .add_enabled(!self.hierarchy_redo.is_empty(), egui::Button::new("↷ 重做"))
                        .clicked()
                    {
                        self.redo_hierarchy()
                    }
                    if ui.button("保存…").clicked() {
                        self.save_hierarchy_document()
                    }
                });
                if ui.button("导入模块库…").clicked() {
                    self.import_hierarchy_library()
                }
                ui.separator();
                ui.label(format!("放置到：{}", self.hierarchy_view_module));
                ui.horizontal(|ui| {
                    ui.label("模块");
                    egui::ComboBox::from_id_salt("module_to_place")
                        .selected_text(if self.hierarchy_module_to_place.is_empty() {
                            "请选择"
                        } else {
                            &self.hierarchy_module_to_place
                        })
                        .show_ui(ui, |ui| {
                            for module in &document.modules {
                                if module.name != self.hierarchy_view_module {
                                    ui.selectable_value(
                                        &mut self.hierarchy_module_to_place,
                                        module.name.clone(),
                                        &module.name,
                                    );
                                }
                            }
                        });
                });
                ui.horizontal(|ui| {
                    ui.label("实例名");
                    ui.text_edit_singleline(&mut self.hierarchy_instance_name);
                });
                if ui
                    .add_enabled(
                        !self.hierarchy_module_to_place.is_empty(),
                        egui::Button::new("＋ 放置模块实例"),
                    )
                    .clicked()
                {
                    self.place_hierarchy_instance()
                }
                ui.separator();
                let Some(parent) = document
                    .modules
                    .iter()
                    .find(|module| module.name == self.hierarchy_view_module)
                else {
                    return;
                };
                ui.horizontal(|ui| {
                    ui.label("实例连接");
                    egui::ComboBox::from_id_salt("instance_connection_editor")
                        .selected_text(if self.hierarchy_selected_instance.is_empty() {
                            "请选择实例"
                        } else {
                            &self.hierarchy_selected_instance
                        })
                        .show_ui(ui, |ui| {
                            for instance in &parent.instances {
                                ui.selectable_value(
                                    &mut self.hierarchy_selected_instance,
                                    instance.name.clone(),
                                    &instance.name,
                                );
                            }
                        });
                });
                if let Some(instance) = parent
                    .instances
                    .iter()
                    .find(|instance| instance.name == self.hierarchy_selected_instance)
                {
                    ui.small(match &instance.cell {
                        CellRef::Module { name } => format!("模块 {name}"),
                        CellRef::Primitive { name, .. } => format!("基础元件 {name}"),
                    });
                    let mut requested = None;
                    for pin in &instance.connections {
                        ui.horizontal(|ui| {
                            ui.monospace(format!("{} [{}]", pin.pin, pin.width));
                            let mut selected = pin.net.clone();
                            egui::ComboBox::from_id_salt(("pin_net", &instance.name, &pin.pin))
                                .selected_text(&selected)
                                .show_ui(ui, |ui| {
                                    for net in
                                        parent.nets.iter().filter(|net| net.width == pin.width)
                                    {
                                        ui.selectable_value(
                                            &mut selected,
                                            net.name.clone(),
                                            &net.name,
                                        );
                                    }
                                });
                            if selected != pin.net {
                                requested = Some((pin.pin.clone(), selected));
                            }
                        });
                    }
                    if let Some((pin, net)) = requested {
                        self.rebind_hierarchy_pin(&instance.name, &pin, &net)
                    }
                }
            });
    }
    fn add_hierarchy_net(&mut self) {
        let Some(mut candidate) = self.hierarchy_netlist.clone() else {
            return;
        };
        match candidate.add_net(
            &self.hierarchy_view_module,
            &self.hierarchy_net_name,
            self.hierarchy_net_width,
        ) {
            Ok(name) => {
                self.hierarchy_selected_net = name.clone();
                self.hierarchy_rename_net = name.clone();
                self.hierarchy_port_net = name.clone();
                self.commit_hierarchy(candidate, format!("已创建网络 {name}"))
            }
            Err(error) => self.status = error,
        }
    }
    fn rename_hierarchy_net(&mut self) {
        let Some(mut candidate) = self.hierarchy_netlist.clone() else {
            return;
        };
        match candidate.rename_net(
            &self.hierarchy_view_module,
            &self.hierarchy_selected_net,
            &self.hierarchy_rename_net,
        ) {
            Ok(name) => {
                self.hierarchy_selected_net = name.clone();
                self.hierarchy_rename_net = name.clone();
                self.commit_hierarchy(candidate, format!("网络已重命名为 {name}"))
            }
            Err(error) => self.status = error,
        }
    }
    fn remove_hierarchy_net(&mut self) {
        let Some(mut candidate) = self.hierarchy_netlist.clone() else {
            return;
        };
        match candidate.remove_net(&self.hierarchy_view_module, &self.hierarchy_selected_net) {
            Ok(()) => {
                let removed = std::mem::take(&mut self.hierarchy_selected_net);
                self.hierarchy_rename_net.clear();
                self.commit_hierarchy(candidate, format!("已删除网络 {removed}"))
            }
            Err(error) => self.status = error,
        }
    }
    fn remove_hierarchy_instance(&mut self) {
        let Some(mut candidate) = self.hierarchy_netlist.clone() else {
            return;
        };
        match candidate.remove_instance(
            &self.hierarchy_view_module,
            &self.hierarchy_selected_instance,
        ) {
            Ok(orphans) => {
                let instance = std::mem::take(&mut self.hierarchy_selected_instance);
                self.commit_hierarchy(
                    candidate,
                    format!(
                        "已删除实例 {instance}，同时清理 {} 条孤立网络",
                        orphans.len()
                    ),
                )
            }
            Err(error) => self.status = error,
        }
    }
    fn add_hierarchy_port(&mut self) {
        let Some(mut candidate) = self.hierarchy_netlist.clone() else {
            return;
        };
        match candidate.add_port(
            &self.hierarchy_view_module,
            &self.hierarchy_port_name,
            self.hierarchy_port_direction,
            &self.hierarchy_port_net,
        ) {
            Ok(name) => {
                self.hierarchy_selected_port = name.clone();
                self.commit_hierarchy(candidate, format!("已创建端口 {name}"))
            }
            Err(error) => self.status = error,
        }
    }
    fn remove_hierarchy_port(&mut self) {
        let Some(mut candidate) = self.hierarchy_netlist.clone() else {
            return;
        };
        match candidate.remove_port(&self.hierarchy_view_module, &self.hierarchy_selected_port) {
            Ok(()) => {
                let port = std::mem::take(&mut self.hierarchy_selected_port);
                self.commit_hierarchy(candidate, format!("已删除端口 {port}"))
            }
            Err(error) => self.status = error,
        }
    }
    fn hierarchy_resource_window(&mut self, ctx: &egui::Context) {
        if !self.hierarchy_window {
            return;
        }
        let Some(document) = self.hierarchy_netlist.clone() else {
            return;
        };
        let Some(module) = document
            .modules
            .iter()
            .find(|module| module.name == self.hierarchy_view_module)
        else {
            return;
        };
        egui::Window::new("层次网络与端口")
            .default_pos(Pos2::new(20., 500.))
            .default_width(350.)
            .resizable(true)
            .show(ctx, |ui| {
                ui.heading("网络");
                ui.horizontal(|ui| {
                    ui.text_edit_singleline(&mut self.hierarchy_net_name);
                    ui.add(
                        egui::DragValue::new(&mut self.hierarchy_net_width)
                            .range(1..=u16::MAX)
                            .suffix(" bit"),
                    );
                    if ui.button("新建").clicked() {
                        self.add_hierarchy_net()
                    }
                });
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt("selected_hierarchy_net")
                        .selected_text(if self.hierarchy_selected_net.is_empty() {
                            "选择网络"
                        } else {
                            &self.hierarchy_selected_net
                        })
                        .show_ui(ui, |ui| {
                            for net in &module.nets {
                                if ui
                                    .selectable_value(
                                        &mut self.hierarchy_selected_net,
                                        net.name.clone(),
                                        format!("{} [{}]", net.name, net.width),
                                    )
                                    .clicked()
                                {
                                    self.hierarchy_rename_net = net.name.clone();
                                    self.hierarchy_port_net = net.name.clone();
                                }
                            }
                        });
                    ui.text_edit_singleline(&mut self.hierarchy_rename_net);
                    if ui
                        .add_enabled(
                            !self.hierarchy_selected_net.is_empty(),
                            egui::Button::new("重命名"),
                        )
                        .clicked()
                    {
                        self.rename_hierarchy_net()
                    }
                    if ui
                        .add_enabled(
                            !self.hierarchy_selected_net.is_empty(),
                            egui::Button::new("删除"),
                        )
                        .clicked()
                    {
                        self.remove_hierarchy_net()
                    }
                });
                ui.separator();
                ui.heading("模块端口");
                ui.horizontal(|ui| {
                    ui.text_edit_singleline(&mut self.hierarchy_port_name);
                    egui::ComboBox::from_id_salt("new_port_direction")
                        .selected_text(match self.hierarchy_port_direction {
                            Direction::Input => "输入",
                            Direction::Output => "输出",
                            Direction::Inout => "双向",
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(
                                &mut self.hierarchy_port_direction,
                                Direction::Input,
                                "输入",
                            );
                            ui.selectable_value(
                                &mut self.hierarchy_port_direction,
                                Direction::Output,
                                "输出",
                            );
                            ui.selectable_value(
                                &mut self.hierarchy_port_direction,
                                Direction::Inout,
                                "双向",
                            );
                        });
                });
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt("new_port_net")
                        .selected_text(if self.hierarchy_port_net.is_empty() {
                            "选择网络"
                        } else {
                            &self.hierarchy_port_net
                        })
                        .show_ui(ui, |ui| {
                            for net in &module.nets {
                                ui.selectable_value(
                                    &mut self.hierarchy_port_net,
                                    net.name.clone(),
                                    format!("{} [{}]", net.name, net.width),
                                );
                            }
                        });
                    if ui
                        .add_enabled(
                            !self.hierarchy_port_net.is_empty(),
                            egui::Button::new("添加端口"),
                        )
                        .clicked()
                    {
                        self.add_hierarchy_port()
                    }
                });
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt("selected_port_remove")
                        .selected_text(if self.hierarchy_selected_port.is_empty() {
                            "选择端口"
                        } else {
                            &self.hierarchy_selected_port
                        })
                        .show_ui(ui, |ui| {
                            for port in &module.ports {
                                ui.selectable_value(
                                    &mut self.hierarchy_selected_port,
                                    port.name.clone(),
                                    format!("{} {:?} [{}]", port.name, port.direction, port.width),
                                );
                            }
                        });
                    if ui
                        .add_enabled(
                            !self.hierarchy_selected_port.is_empty(),
                            egui::Button::new("删除端口"),
                        )
                        .clicked()
                    {
                        self.remove_hierarchy_port()
                    }
                });
                ui.separator();
                ui.heading("实例");
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt("selected_instance_remove")
                        .selected_text(if self.hierarchy_selected_instance.is_empty() {
                            "选择实例"
                        } else {
                            &self.hierarchy_selected_instance
                        })
                        .show_ui(ui, |ui| {
                            for instance in &module.instances {
                                ui.selectable_value(
                                    &mut self.hierarchy_selected_instance,
                                    instance.name.clone(),
                                    &instance.name,
                                );
                            }
                        });
                    if ui
                        .add_enabled(
                            !self.hierarchy_selected_instance.is_empty(),
                            egui::Button::new("删除实例"),
                        )
                        .clicked()
                    {
                        self.remove_hierarchy_instance()
                    }
                });
            });
    }
    fn export_hierarchy_vcd(&mut self) {
        let Some(session) = self.hierarchy_session.as_ref() else {
            self.status = "尚未加载层次会话".into();
            return;
        };
        if let Some(path) = rfd::FileDialog::new()
            .set_title("导出层次事件 VCD")
            .add_filter("Value Change Dump", &["vcd"])
            .set_file_name("hierarchy.vcd")
            .save_file()
        {
            self.status = session
                .export_vcd(&path)
                .map(|_| format!("层次 VCD 已导出：{}", path.display()))
                .unwrap_or_else(|error| error)
        }
    }
    fn hierarchy_wave_window(&mut self, ctx: &egui::Context) {
        if !self.hierarchy_window {
            return;
        }
        egui::Window::new("层次逻辑分析仪")
            .default_pos(Pos2::new(500., 120.))
            .default_size(Vec2::new(700., 430.))
            .resizable(true)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label("显示时间跨度");
                    ui.add(
                        egui::DragValue::new(&mut self.hierarchy_wave_span_ps)
                            .range(1..=u64::MAX)
                            .suffix(" ps"),
                    );
                    if ui.small_button("−").on_hover_text("缩小波形").clicked() {
                        self.hierarchy_wave_span_ps = self.hierarchy_wave_span_ps.saturating_mul(2)
                    }
                    if ui.small_button("+").on_hover_text("放大波形").clicked() {
                        self.hierarchy_wave_span_ps = (self.hierarchy_wave_span_ps / 2).max(1)
                    }
                    if ui.button("导出 VCD…").clicked() {
                        self.export_hierarchy_vcd()
                    }
                    ui.label("路径筛选");
                    ui.text_edit_singleline(&mut self.hierarchy_wave_filter);
                });
                let end = self
                    .hierarchy_session
                    .as_ref()
                    .map(HierarchicalSession::time)
                    .unwrap_or(0);
                let start = end.saturating_sub(self.hierarchy_wave_span_ps);
                ui.small(format!(
                    "时间轴 {start} → {end} ps；显示精确事件变化，最多 32 条匹配信号。"
                ));
                ui.separator();
                let Some(session) = self.hierarchy_session.as_ref() else {
                    ui.label("尚未加载层次会话");
                    return;
                };
                let mut names: Vec<_> = session
                    .waveforms()
                    .keys()
                    .filter(|name| {
                        self.hierarchy_wave_filter.is_empty()
                            || name.contains(&self.hierarchy_wave_filter)
                    })
                    .cloned()
                    .collect();
                names.sort();
                if names.is_empty() {
                    ui.label("推进会话后将记录所有层次网络；当前筛选没有匹配信号。");
                    return;
                }
                egui::ScrollArea::vertical().show(ui, |ui| {
                    for name in names.into_iter().take(32) {
                        Self::draw_hierarchy_trace(
                            ui,
                            &name,
                            &session.waveforms()[&name],
                            start,
                            end,
                        );
                    }
                });
            });
    }
    fn load_memory(&mut self, id: NodeId) {
        let Some(node) = self.circuit.nodes.iter().find(|n| n.id == id) else {
            return;
        };
        let (width, depth) = (
            node.width.max(1) as usize,
            1usize << node.address_width.clamp(1, 16),
        );
        if let Some(path) = rfd::FileDialog::new()
            .set_title("加载内存映像")
            .add_filter("内存映像", &["hex", "mem", "bin"])
            .pick_file()
        {
            match memory_io::load_file(&path, width, depth) {
                Ok(mut words) => {
                    while words
                        .last()
                        .is_some_and(|w| w.0.iter().all(|v| *v == Logic4::Zero))
                    {
                        words.pop();
                    }
                    self.save_undo();
                    if let Some(node) = self.circuit.nodes.iter_mut().find(|n| n.id == id) {
                        node.source_text = memory_io::editor_text(&words);
                        node.memory = words;
                    }
                    self.circuit.evaluate();
                    self.status = format!("已加载内存映像：{}", path.display())
                }
                Err(e) => self.status = e,
            }
        }
    }
    fn save_memory(&mut self, id: NodeId) {
        let Some(node) = self.circuit.nodes.iter().find(|n| n.id == id) else {
            return;
        };
        if let Some(path) = rfd::FileDialog::new()
            .set_title("导出内存映像")
            .add_filter("Verilog HEX", &["hex", "mem"])
            .add_filter("原始二进制", &["bin"])
            .set_file_name("memory.hex")
            .save_file()
        {
            self.status = memory_io::save_file(&path, &node.memory, node.width.max(1) as usize)
                .map(|_| format!("已导出内存映像：{}", path.display()))
                .unwrap_or_else(|e| e)
        }
    }
    fn save_undo(&mut self) {
        self.undo.push(self.circuit.clone());
        if self.undo.len() > UNDO_MAX {
            self.undo.remove(0);
        }
        self.redo.clear();
    }
    fn undo(&mut self) {
        if let Some(c) = self.undo.pop() {
            self.redo.push(self.circuit.clone());
            self.circuit = c;
            self.selected.clear();
            self.selected_wire = None;
            self.wiring = None;
            self.status = "已撤销".into();
        }
    }
    fn redo(&mut self) {
        if let Some(c) = self.redo.pop() {
            self.undo.push(self.circuit.clone());
            self.circuit = c;
            self.selected.clear();
            self.selected_wire = None;
            self.wiring = None;
            self.status = "已重做".into();
        }
    }
    fn delete_selected(&mut self) {
        if self.selected.is_empty() && self.selected_wire.is_none() {
            return;
        }
        self.save_undo();
        for id in self.selected.drain().collect::<Vec<_>>() {
            self.circuit.remove(id)
        }
        if let Some(i) = self.selected_wire.take()
            && i < self.circuit.wires.len()
        {
            self.circuit.wires.remove(i);
        }
        self.status = "已删除选中内容".into();
    }
    fn copy(&mut self) {
        self.clipboard = self
            .circuit
            .nodes
            .iter()
            .filter(|n| self.selected.contains(&n.id))
            .map(|n| (n.kind, n.pos))
            .collect();
        self.status = format!("已复制 {} 个元件", self.clipboard.len());
    }
    fn paste(&mut self) {
        if self.clipboard.is_empty() {
            return;
        }
        self.save_undo();
        self.selected.clear();
        for (k, p) in self.clipboard.clone() {
            let id = self.circuit.add(k, p + Vec2::splat(30.));
            self.selected.insert(id);
        }
        for (_, p) in &mut self.clipboard {
            *p += Vec2::splat(30.)
        }
        self.status = "已粘贴".into();
    }
    fn assemble_source(&mut self) -> bool {
        match assemble(&self.assembly_source, &self.assembly_isa) {
            Ok(AssemblyResult {
                words,
                listing,
                symbols,
            }) => {
                let mut text = String::new();
                for line in listing {
                    text.push_str(&format!(
                        "{:04X}  {:>18}  L{:>4}  {}\n",
                        line.address,
                        line.word.display_value(),
                        line.line,
                        line.source
                    ));
                }
                if !symbols.is_empty() {
                    text.push_str("\n符号表\n");
                    let mut symbols: Vec<_> = symbols.into_iter().collect();
                    symbols.sort_by(|a, b| a.0.cmp(&b.0));
                    for (name, address) in symbols {
                        text.push_str(&format!("{name:<24} 0x{address:04X}\n"));
                    }
                }
                self.assembly_words = words;
                self.assembly_listing = text;
                self.assembly_diagnostics = format!(
                    "汇编成功：{} 个 {} bit 字",
                    self.assembly_words.len(),
                    self.assembly_isa.word_bits
                );
                self.status = self.assembly_diagnostics.clone();
                true
            }
            Err(errors) => {
                self.assembly_words.clear();
                self.assembly_listing.clear();
                self.assembly_diagnostics = errors
                    .into_iter()
                    .map(|error| {
                        if error.line == 0 {
                            error.message
                        } else {
                            format!("第 {} 行：{}", error.line, error.message)
                        }
                    })
                    .collect::<Vec<_>>()
                    .join("\n");
                self.status = "汇编失败；请查看诊断".into();
                false
            }
        }
    }
    fn open_assembly_source(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("打开汇编源文件")
            .add_filter("Assembly", &["asm", "s"])
            .pick_file()
        {
            match std::fs::read_to_string(&path) {
                Ok(source) => {
                    self.assembly_source = source;
                    self.assembly_words.clear();
                    self.assembly_listing.clear();
                    self.assembly_diagnostics = format!("已打开：{}", path.display());
                }
                Err(error) => self.assembly_diagnostics = format!("源文件读取失败：{error}"),
            }
        }
    }
    fn save_assembly_source(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("保存汇编源文件")
            .add_filter("Assembly", &["asm", "s"])
            .set_file_name("program.asm")
            .save_file()
        {
            self.assembly_diagnostics = std::fs::write(&path, &self.assembly_source)
                .map(|_| format!("源文件已保存：{}", path.display()))
                .unwrap_or_else(|error| format!("源文件写入失败：{error}"));
        }
    }
    fn load_isa_definition(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("加载 HiFPGA ISA 描述")
            .add_filter("HiFPGA ISA", &["json"])
            .pick_file()
        {
            let loaded = std::fs::read_to_string(&path)
                .map_err(|error| format!("ISA 读取失败：{error}"))
                .and_then(|text| {
                    serde_json::from_str::<IsaDefinition>(&text)
                        .map_err(|error| format!("ISA JSON 错误：{error}"))
                })
                .and_then(|isa| {
                    isa.validate()?;
                    Ok(isa)
                });
            match loaded {
                Ok(isa) => {
                    self.assembly_isa = isa;
                    self.assembly_words.clear();
                    self.assembly_listing.clear();
                    self.assembly_diagnostics = format!("已加载 ISA：{}", self.assembly_isa.name);
                }
                Err(error) => self.assembly_diagnostics = error,
            }
        }
    }
    fn export_assembly_image(&mut self) {
        if !self.assemble_source() {
            return;
        }
        if let Some(path) = rfd::FileDialog::new()
            .set_title("导出程序镜像")
            .add_filter("Verilog HEX", &["hex", "mem"])
            .add_filter("原始二进制", &["bin"])
            .set_file_name("program.hex")
            .save_file()
        {
            self.assembly_diagnostics = memory_io::save_file(
                &path,
                &self.assembly_words,
                self.assembly_isa.word_bits as usize,
            )
            .map(|_| format!("程序镜像已导出：{}", path.display()))
            .unwrap_or_else(|error| error);
        }
    }
    fn load_assembly_into_memory(&mut self) {
        if !self.assemble_source() {
            return;
        }
        if self.selected.len() != 1 {
            self.assembly_diagnostics = "请在电路编辑器中选中一个 ROM 或 RAM".into();
            return;
        }
        let id = *self.selected.iter().next().unwrap();
        let Some(node) = self.circuit.nodes.iter().find(|node| node.id == id) else {
            return;
        };
        if !matches!(node.kind, GateKind::Rom | GateKind::Ram) {
            self.assembly_diagnostics = "选中元件不是 ROM/RAM".into();
            return;
        }
        if node.width != self.assembly_isa.word_bits as u16 {
            self.assembly_diagnostics = format!(
                "存储器为 {} bit，当前 ISA 指令字为 {} bit",
                node.width, self.assembly_isa.word_bits
            );
            return;
        }
        let depth = 1usize << node.address_width.clamp(1, 16);
        if self.assembly_words.len() > depth {
            self.assembly_diagnostics = format!(
                "程序需要 {} 个字，存储器容量仅 {} 个字",
                self.assembly_words.len(),
                depth
            );
            return;
        }
        self.save_undo();
        if let Some(node) = self.circuit.nodes.iter_mut().find(|node| node.id == id) {
            node.memory = self.assembly_words.clone();
            node.source_text = memory_io::editor_text(&node.memory);
        }
        self.circuit.evaluate();
        self.assembly_diagnostics = format!(
            "已向 {} #{} 装载 {} 个字",
            self.circuit
                .nodes
                .iter()
                .find(|node| node.id == id)
                .unwrap()
                .kind
                .name(),
            id,
            self.assembly_words.len()
        );
        self.status = self.assembly_diagnostics.clone();
    }
    fn load_assembly_into_cpu(&mut self) {
        if self.assembly_isa != IsaDefinition::hirisc16() {
            self.assembly_diagnostics =
                "当前执行器只支持内置 HiRISC-16；自定义 ISA 仍可汇编和导出镜像".into();
            return;
        }
        if !self.assemble_source() {
            return;
        }
        match self.cpu.load_program(&self.assembly_words) {
            Ok(()) => {
                self.cpu_running = false;
                self.cpu_last_tick = Instant::now();
                self.assembly_diagnostics = format!(
                    "程序已装载到 HiRISC-16：{} 个字，入口 PC=0x0000",
                    self.assembly_words.len()
                );
                self.status = self.assembly_diagnostics.clone();
            }
            Err(error) => self.assembly_diagnostics = error,
        }
    }
    fn step_cpu(&mut self) {
        match self.cpu.step() {
            Ok(trace) => {
                let message = format!(
                    "周期 {} · PC 0x{:04X} · {}",
                    trace.cycle, trace.pc, trace.disassembly
                );
                self.assembly_diagnostics = message.clone();
                self.status = message;
                if self.cpu.stop != CpuStop::Running {
                    self.cpu_running = false;
                }
            }
            Err(error) => {
                self.cpu_running = false;
                self.assembly_diagnostics = error;
            }
        }
    }
    fn tick_cpu(&mut self) {
        if !self.cpu_running {
            self.cpu_last_tick = Instant::now();
            return;
        }
        if self.cpu.stop != CpuStop::Running {
            self.cpu_running = false;
            return;
        }
        let elapsed = self.cpu_last_tick.elapsed().as_secs_f32();
        let count = (elapsed * self.cpu_hz).floor() as usize;
        if count == 0 {
            return;
        }
        self.cpu_last_tick = Instant::now();
        for _ in 0..count.min(1_000) {
            if self.cpu_breakpoints.contains(&self.cpu.pc) {
                self.cpu_running = false;
                self.assembly_diagnostics = format!("命中断点：PC=0x{:04X}", self.cpu.pc);
                break;
            }
            self.step_cpu();
            if !self.cpu_running {
                break;
            }
        }
    }
    fn add_cpu_breakpoint(&mut self) {
        let raw = self.cpu_breakpoint_text.trim();
        let parsed = raw
            .strip_prefix("0x")
            .or_else(|| raw.strip_prefix("0X"))
            .map_or_else(|| raw.parse::<u16>(), |hex| u16::from_str_radix(hex, 16));
        match parsed {
            Ok(address) if (address as usize) < self.cpu.memory.len() => {
                self.cpu_breakpoints.insert(address);
                self.cpu_breakpoint_text.clear();
                self.assembly_diagnostics = format!("已添加断点 0x{address:04X}");
            }
            _ => self.assembly_diagnostics = "断点地址无效（可输入十进制或 0x 十六进制）".into(),
        }
    }
    fn export_cpu_vcd(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("导出 CPU 执行波形")
            .add_filter("Value Change Dump", &["vcd"])
            .set_file_name("hirisc16-trace.vcd")
            .save_file()
        {
            self.assembly_diagnostics = self
                .cpu
                .export_vcd(&path)
                .map(|_| format!("CPU 执行波形已导出：{}", path.display()))
                .unwrap_or_else(|error| error);
        }
    }
    fn import_device_bus(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("导入 HiFPGA 设备总线配置")
            .add_filter("HiFPGA Device Bus", &["json"])
            .pick_file()
        {
            let loaded = std::fs::read_to_string(&path)
                .map_err(|error| format!("设备配置读取失败：{error}"))
                .and_then(|text| {
                    serde_json::from_str::<DeviceBus>(&text)
                        .map_err(|error| format!("设备配置 JSON 错误：{error}"))
                })
                .and_then(|bus| {
                    bus.validate()?;
                    Ok(bus)
                });
            match loaded {
                Ok(mut bus) => {
                    bus.reset();
                    self.cpu.devices = bus;
                    self.cpu_running = false;
                    self.assembly_diagnostics = format!("已导入设备配置：{}", path.display());
                }
                Err(error) => self.assembly_diagnostics = error,
            }
        }
    }
    fn export_device_bus(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("导出 HiFPGA 设备总线配置")
            .add_filter("HiFPGA Device Bus", &["json"])
            .set_file_name("hirisc16-devices.json")
            .save_file()
        {
            self.assembly_diagnostics = serde_json::to_string_pretty(&self.cpu.devices)
                .map_err(|error| format!("设备配置序列化失败：{error}"))
                .and_then(|text| {
                    std::fs::write(&path, text)
                        .map_err(|error| format!("设备配置写入失败：{error}"))
                })
                .map(|_| format!("设备配置已导出：{}", path.display()))
                .unwrap_or_else(|error| error);
        }
    }
    fn shortcuts(&mut self, ctx: &egui::Context) {
        let cmd = Modifiers::COMMAND;
        let text_focused = ctx.wants_keyboard_input();
        if self.tab == Tab::Editor && !text_focused {
            if ctx.input_mut(|i| i.consume_key(cmd, Key::Z)) {
                self.undo()
            }
            if ctx.input_mut(|i| i.consume_key(cmd, Key::Y))
                || ctx.input_mut(|i| i.consume_key(cmd | Modifiers::SHIFT, Key::Z))
            {
                self.redo()
            }
            if ctx.input_mut(|i| i.consume_key(cmd, Key::C)) {
                self.copy()
            }
            if ctx.input_mut(|i| i.consume_key(cmd, Key::V)) {
                self.paste()
            }
            if ctx.input_mut(|i| i.consume_key(cmd, Key::A)) {
                self.selected = self.circuit.nodes.iter().map(|n| n.id).collect();
                self.status = "已全选".into()
            }
            if ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::V)) {
                self.selection_tool = true;
                self.wiring = None;
                self.status = "选择/框选模式".into()
            }
            if ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Delete))
                || ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Backspace))
            {
                self.delete_selected()
            }
        }
        if ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Escape)) {
            self.selection_tool = true;
            self.selection_drag_start = None;
            self.selected.clear();
            self.selected_wire = None;
            self.wiring = None;
            self.hierarchy_wire_source_net.clear();
            self.status = "已取消操作".into()
        }
        if !text_focused
            && self.tab != Tab::Assembly
            && ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Space))
        {
            self.paused = !self.paused
        }
        if self.tab == Tab::Wave && ctx.input_mut(|i| i.consume_key(cmd, Key::Plus)) {
            self.wave_span_secs = (self.wave_span_secs / 1.5).max(0.4)
        }
        if self.tab == Tab::Wave && ctx.input_mut(|i| i.consume_key(cmd, Key::Minus)) {
            self.wave_span_secs = (self.wave_span_secs * 1.5).min(160.)
        }
        if self.tab == Tab::Wave && ctx.input_mut(|i| i.consume_key(cmd, Key::Num0)) {
            self.wave_span_secs = self.recorded_secs().max(0.4)
        }
    }
    fn recorded_secs(&self) -> f32 {
        self.waves.values().map(|w| w.len()).max().unwrap_or(0) as f32 * SAMPLE_MS as f32 / 1000.
    }
    fn samples_for(seconds: f32) -> usize {
        ((seconds * 1000. / SAMPLE_MS as f32).round() as usize).clamp(2, SAMPLES)
    }
    fn node_size(kind: GateKind) -> Vec2 {
        Vec2::new(
            if kind == GateKind::Input { 96. } else { 72. },
            (kind.inputs() as f32 * 20. + 10.).max(50.),
        )
    }
    fn properties_ui(&mut self, ui: &mut egui::Ui) {
        if self.selected.len() != 1 {
            return;
        }
        let id = *self.selected.iter().next().unwrap();
        let Some(node) = self.circuit.nodes.iter().find(|n| n.id == id) else {
            return;
        };
        let (
            mut label,
            mut width,
            mut delay,
            mut period,
            mut bit_index,
            mut address_width,
            mut source_text,
            memory,
            kind,
        ) = (
            node.label.clone(),
            node.width,
            node.delay_ps,
            node.clock_period_ms,
            node.bit_index,
            node.address_width,
            node.source_text.clone(),
            node.memory.clone(),
            node.kind,
        );
        ui.heading("属性");
        ui.label(format!("{} #{}", kind.name(), id));
        let name = ui.text_edit_singleline(&mut label);
        let width_response = ui.add_enabled(
            kind != GateKind::BitSelect,
            egui::DragValue::new(&mut width)
                .range(1..=256)
                .suffix(" bit")
                .prefix("位宽 "),
        );
        let delay_response = ui.add(
            egui::DragValue::new(&mut delay)
                .range(0..=1_000_000_000_u64)
                .suffix(" ps")
                .prefix("延迟 "),
        );
        let period_response = if kind == GateKind::Clock {
            Some(
                ui.add(
                    egui::DragValue::new(&mut period)
                        .range(2..=86_400_000_u64)
                        .suffix(" ms")
                        .prefix("周期 "),
                ),
            )
        } else {
            None
        };
        let index_response = if matches!(kind, GateKind::BitSelect | GateKind::BusSlice) {
            Some(
                ui.add(
                    egui::DragValue::new(&mut bit_index)
                        .range(0..=255)
                        .prefix("起始位 "),
                ),
            )
        } else {
            None
        };
        let source_response = if kind == GateKind::Constant {
            ui.label("常量值（0x / 0b / 十进制，可含 X/Z）");
            Some(ui.text_edit_singleline(&mut source_text))
        } else {
            None
        };
        let address_response = if matches!(kind, GateKind::Rom | GateKind::Ram) {
            Some(
                ui.add(
                    egui::DragValue::new(&mut address_width)
                        .range(1..=16)
                        .suffix(" bit")
                        .prefix("地址位宽 "),
                ),
            )
        } else {
            None
        };
        let memory_response = if matches!(kind, GateKind::Rom | GateKind::Ram) {
            ui.label("初始化内容（每行一个字，地址从0递增）");
            Some(
                ui.add(
                    egui::TextEdit::multiline(&mut source_text)
                        .desired_rows(5)
                        .code_editor(),
                ),
            )
        } else {
            None
        };
        let (mut load_clicked, mut save_clicked) = (false, false);
        if matches!(kind, GateKind::Rom | GateKind::Ram) {
            ui.horizontal(|ui| {
                load_clicked = ui.button("加载 HEX/BIN…").clicked();
                save_clicked = ui.button("导出…").clicked();
            });
            let depth = 1usize << address_width.clamp(1, 16);
            ui.horizontal(|ui| {
                ui.label("查看地址");
                ui.add(
                    egui::DragValue::new(&mut self.memory_view_address)
                        .range(0..=depth.saturating_sub(1))
                        .hexadecimal(1, false, true),
                );
            });
            egui::Grid::new(("memory_preview", id))
                .striped(true)
                .show(ui, |ui| {
                    ui.label("地址");
                    ui.label("值");
                    ui.end_row();
                    for address in
                        self.memory_view_address..(self.memory_view_address + 8).min(depth)
                    {
                        ui.monospace(format!("0x{address:04X}"));
                        ui.monospace(
                            memory
                                .get(address)
                                .map(LogicBus::display_value)
                                .unwrap_or_else(|| {
                                    format!("0x{:0width$X}", 0, width = width.div_ceil(4) as usize)
                                }),
                        );
                        ui.end_row();
                    }
                });
        }
        if kind == GateKind::BitSelect {
            width = 1
        }
        if kind == GateKind::BusConcat {
            ui.small("输出位宽应设置为 LOW 与 HIGH 输入位宽之和。 ");
        }
        let extra = [
            period_response.as_ref(),
            index_response.as_ref(),
            address_response.as_ref(),
        ];
        let text_started = source_response.as_ref().is_some_and(|r| r.gained_focus())
            || memory_response.as_ref().is_some_and(|r| r.gained_focus());
        let text_changed = source_response.as_ref().is_some_and(|r| r.changed())
            || memory_response.as_ref().is_some_and(|r| r.changed());
        let text_stopped = source_response.as_ref().is_some_and(|r| r.lost_focus())
            || memory_response.as_ref().is_some_and(|r| r.lost_focus());
        let started = name.gained_focus()
            || text_started
            || width_response.drag_started()
            || delay_response.drag_started()
            || extra.iter().flatten().any(|r| r.drag_started());
        let stopped = width_response.drag_stopped()
            || delay_response.drag_stopped()
            || extra.iter().flatten().any(|r| r.drag_stopped());
        let changed = name.changed()
            || text_changed
            || width_response.changed()
            || delay_response.changed()
            || extra.iter().flatten().any(|r| r.changed());
        if started {
            self.save_undo();
            self.property_gesture = true
        }
        if changed && !self.property_gesture {
            self.save_undo()
        }
        if changed {
            let parsed_memory: Vec<_> = source_text
                .lines()
                .filter(|line| !line.trim().is_empty())
                .take(1usize << address_width.clamp(1, 16))
                .map(|line| {
                    LogicBus::parse(line, width.max(1) as usize)
                        .unwrap_or_else(|_| LogicBus::new(width.max(1) as usize, Logic4::X))
                })
                .collect();
            if let Some(node) = self.circuit.nodes.iter_mut().find(|n| n.id == id) {
                node.label = label;
                node.width = width.max(1);
                node.delay_ps = delay;
                node.clock_period_ms = period.max(2);
                node.bit_index = bit_index;
                node.address_width = address_width.clamp(1, 16);
                node.source_text = source_text;
                if matches!(kind, GateKind::Rom | GateKind::Ram) {
                    node.memory = parsed_memory;
                }
            }
            self.circuit.evaluate();
            self.status = if kind == GateKind::Constant {
                match LogicBus::parse(
                    &self
                        .circuit
                        .nodes
                        .iter()
                        .find(|n| n.id == id)
                        .unwrap()
                        .source_text,
                    width as usize,
                ) {
                    Ok(bus) => format!("常量 = {}", bus.display_value()),
                    Err(e) => format!("{e}；当前输出 X"),
                }
            } else if matches!(kind, GateKind::Rom | GateKind::Ram) {
                format!(
                    "存储器属性已更新：{}字 × {}bit",
                    1usize << address_width.clamp(1, 16),
                    width
                )
            } else {
                "元件属性已更新".into()
            }
        }
        if stopped || name.lost_focus() || text_stopped {
            self.property_gesture = false
        }
        if load_clicked {
            self.load_memory(id)
        }
        if save_clicked {
            self.save_memory(id)
        }
        ui.separator();
    }
    fn calculate_static(&mut self) {
        let mut c = self.circuit.clone();
        self.static_waves.clear();
        for i in 0..SAMPLES {
            let time_ms = self.static_duration * 1000. * i as f32 / (SAMPLES - 1) as f32;
            for n in &mut c.nodes {
                if n.kind == GateKind::Clock {
                    let period = n.clock_period_ms.max(2) as f32;
                    n.value = (time_ms % period) < period / 2.
                }
            }
            c.tick_sequential();
            c.evaluate();
            if let Ok(buses) = c.evaluate_buses() {
                for (id, bus) in buses {
                    self.static_waves.entry(id).or_default().push_back(bus);
                }
            }
        }
        self.wave_span_secs = self.static_duration;
        self.status = format!("已计算 0–{:.1} 秒静态波形", self.static_duration);
    }
    fn sample(&mut self) {
        if self.paused || self.last_sample.elapsed() < Duration::from_millis(SAMPLE_MS) {
            return;
        }
        self.last_sample = Instant::now();
        self.sample_index += 1;
        let time_ms = self.sample_index as f32 * SAMPLE_MS as f32;
        for n in &mut self.circuit.nodes {
            if n.kind == GateKind::Clock {
                let period = n.clock_period_ms.max(2) as f32;
                n.value = (time_ms % period) < period / 2.
            }
        }
        self.circuit.tick_sequential();
        self.circuit.evaluate();
        let ids: HashSet<_> = self.circuit.nodes.iter().map(|n| n.id).collect();
        self.waves.retain(|id, _| ids.contains(id));
        if let Ok(buses) = self.circuit.evaluate_buses() {
            for (id, bus) in buses {
                let w = self.waves.entry(id).or_default();
                w.push_back(bus);
                if w.len() > SAMPLES {
                    w.pop_front();
                }
            }
        }
    }
    fn top(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::top("top").show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.heading("HiFPGA");
                ui.menu_button("文件", |ui| {
                    if ui.button("打开工程…").clicked() {
                        ui.close();
                        self.open_project()
                    }
                    if ui.button("保存工程…").clicked() {
                        ui.close();
                        self.save_project()
                    }
                    ui.separator();
                    if ui.button("导出 VCD 波形…").clicked() {
                        ui.close();
                        self.export_wave_vcd()
                    }
                    if ui.button("导出 SystemVerilog…").clicked() {
                        ui.close();
                        self.export_sv()
                    }
                    if ui.button("导出 SVG 电路图…").clicked() {
                        ui.close();
                        self.export_svg()
                    }
                    if ui.button("导出层次化 JSON 网表…").clicked() {
                        ui.close();
                        self.export_hierarchical_netlist()
                    }
                    if ui.button("验证层次化 JSON 网表…").clicked() {
                        ui.close();
                        self.validate_hierarchical_netlist()
                    }
                    if ui.button("仿真层次化 JSON 网表…").clicked() {
                        ui.close();
                        self.open_hierarchy_simulator()
                    }
                });
                ui.separator();
                ui.selectable_value(&mut self.tab, Tab::Editor, "电路编辑器");
                ui.selectable_value(&mut self.tab, Tab::Wave, "逻辑波形");
                ui.selectable_value(&mut self.tab, Tab::Assembly, "汇编与程序");
                ui.selectable_value(&mut self.tab, Tab::About, "关于");
                ui.separator();
                if ui
                    .add_enabled(!self.undo.is_empty(), egui::Button::new("↶ 撤销"))
                    .clicked()
                {
                    self.undo()
                }
                if ui
                    .add_enabled(!self.redo.is_empty(), egui::Button::new("↷ 重做"))
                    .clicked()
                {
                    self.redo()
                }
                if ui.button("▣ 选中内容创建模块…").clicked() {
                    self.export_selected_module()
                }
                if ui
                    .button("ALU 样例")
                    .on_hover_text("加载由 AND、XOR 和 MUX 搭建的 4 位最简 ALU")
                    .clicked()
                {
                    self.load_alu_example()
                }
                if ui.button("⚡ 重新布局").clicked() {
                    self.save_undo();
                    self.status = self
                        .circuit
                        .allocate()
                        .map(|_| "运行时布局完成".into())
                        .unwrap_or_else(|e| e)
                }
                if ui.button("清空").clicked() {
                    self.save_undo();
                    self.circuit = Circuit::default();
                    self.selected.clear();
                    self.status = "画布已清空".into()
                }
                ui.checkbox(&mut self.mini_wave, "电路旁波形");
                if ui.small_button("−").on_hover_text("缩小电路画布").clicked() {
                    self.canvas_zoom = (self.canvas_zoom / 1.15).max(0.5)
                }
                if ui
                    .button(format!("{:.0}%", self.canvas_zoom * 100.))
                    .on_hover_text("恢复 100%")
                    .clicked()
                {
                    self.canvas_zoom = 1.
                }
                if ui.small_button("+").on_hover_text("放大电路画布").clicked() {
                    self.canvas_zoom = (self.canvas_zoom * 1.15).min(2.5)
                }
            });
        });
    }
    fn editor(&mut self, ctx: &egui::Context) {
        egui::SidePanel::left("palette")
            .resizable(false)
            .default_width(180.)
            .show(ctx, |ui| {
                ui.heading("工具与元件库");
                if ui
                    .selectable_label(self.selection_tool, "▢ 选择 / 框选（V）")
                    .on_hover_text("空白处拖拽框选；不会放置元件")
                    .clicked()
                {
                    self.selection_tool = true;
                    self.wiring = None;
                    self.status = "选择/框选模式：拖拽空白画布框选元件".into();
                }
                ui.separator();
                ui.label(if self.selection_tool {
                    "当前：选择模式"
                } else {
                    "当前：放置模式"
                });
                egui::ScrollArea::vertical().show(ui, |ui| {
                    for category in ["输入 / 输出", "组合逻辑", "时序逻辑", "存储器"] {
                        ui.collapsing(category, |ui| {
                            for kind in GateKind::ALL
                                .into_iter()
                                .filter(|kind| kind.category() == category)
                            {
                                if ui
                                    .selectable_label(
                                        !self.selection_tool && self.tool == kind,
                                        kind.name(),
                                    )
                                    .clicked()
                                {
                                    self.tool = kind;
                                    self.selection_tool = false;
                                    self.selection_drag_start = None;
                                    self.status = format!(
                                        "放置模式：点击空白画布放置 {}；按 V 返回选择",
                                        kind.name()
                                    );
                                }
                            }
                        });
                    }
                    ui.separator();
                    ui.small(
                        "V：选择/框选模式\nCtrl+框选：追加选择\n从左向右：完全包含\n从右向左：相交即选\n蓝端口 → 橙端口：连线\nCtrl+单击：多选\nDelete：删除",
                    );
                });
            });
        egui::SidePanel::right("fpga")
            .resizable(false)
            .default_width(235.)
            .show(ctx, |ui| {
                self.properties_ui(ui);
                ui.heading("FPGA 资源");
                let used = self
                    .circuit
                    .nodes
                    .iter()
                    .filter(|n| n.slot.is_some())
                    .count();
                ui.label(format!("LUT  {used} / {}", self.circuit.slots));
                ui.add(egui::ProgressBar::new(
                    used as f32 / self.circuit.slots as f32,
                ));
                ui.separator();
                egui::ScrollArea::vertical().show(ui, |ui| {
                    for s in 0..self.circuit.slots {
                        let n = self.circuit.nodes.iter().find(|n| n.slot == Some(s));
                        let text = n
                            .map(|n| format!("{s:02}  {} #{}", n.kind.name(), n.id))
                            .unwrap_or_else(|| format!("{s:02}  空闲"));
                        ui.colored_label(
                            if n.is_some() {
                                Color32::from_rgb(90, 210, 150)
                            } else {
                                Color32::GRAY
                            },
                            text,
                        );
                    }
                });
            });
        egui::CentralPanel::default().show(ctx, |ui| self.canvas(ui));
        if self.mini_wave {
            self.mini_wave_window(ctx)
        }
    }
    fn canvas(&mut self, ui: &mut egui::Ui) {
        let (response, p) = ui.allocate_painter(ui.available_size(), Sense::click_and_drag());
        if response.hovered() {
            let scroll = ui.input(|i| {
                if i.modifiers.ctrl {
                    i.raw_scroll_delta.y
                } else {
                    0.
                }
            });
            if scroll.abs() > 0.1 {
                self.canvas_zoom = (self.canvas_zoom * (scroll / 500.).exp()).clamp(0.5, 2.5)
            }
        }
        let z = self.canvas_zoom;
        let rect = response.rect;
        let mut x = rect.left();
        while x < rect.right() {
            p.line_segment(
                [Pos2::new(x, rect.top()), Pos2::new(x, rect.bottom())],
                Stroke::new(1.0_f32, Color32::from_gray(38)),
            );
            x += 25. * z
        }
        let mut y = rect.top();
        while y < rect.bottom() {
            p.line_segment(
                [Pos2::new(rect.left(), y), Pos2::new(rect.right(), y)],
                Stroke::new(1.0_f32, Color32::from_gray(38)),
            );
            y += 25. * z
        }
        let origin = rect.min.to_vec2();
        if self.selection_tool && response.hovered() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
        }
        if self.selection_tool && self.wiring.is_none() && response.drag_started() {
            self.selection_drag_start = response.interact_pointer_pos();
            self.selection_drag_additive = ui.input(|input| {
                input.modifiers.command || input.modifiers.ctrl || input.modifiers.shift
            });
            if !self.selection_drag_additive {
                self.selected.clear();
                self.selected_wire = None;
            }
        }
        if self.selection_tool
            && let Some(start) = self.selection_drag_start
            && let Some(current) = response
                .interact_pointer_pos()
                .or_else(|| ui.input(|input| input.pointer.latest_pos()))
        {
            let area = Rect::from_two_pos(start, current).intersect(rect);
            let crossing = current.x < start.x;
            let color = if crossing {
                Color32::from_rgb(255, 185, 70)
            } else {
                Color32::from_rgb(80, 170, 255)
            };
            p.rect_filled(
                area,
                0.,
                Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 30),
            );
            p.rect_stroke(area, 0., Stroke::new(1.5_f32, color), StrokeKind::Inside);
            p.text(
                area.left_top() + Vec2::new(4., 4.),
                Align2::LEFT_TOP,
                if crossing {
                    "相交选择"
                } else {
                    "包含选择"
                },
                FontId::proportional(11.),
                color,
            );
            if response.drag_stopped() {
                let hits: Vec<_> = self
                    .circuit
                    .nodes
                    .iter()
                    .filter_map(|node| {
                        let node_rect = Rect::from_min_size(
                            Pos2::new(origin.x + node.pos.x * z, origin.y + node.pos.y * z),
                            Self::node_size(node.kind) * z,
                        );
                        selection_matches(node_rect, area, crossing).then_some(node.id)
                    })
                    .collect();
                self.selected.extend(hits);
                self.selected_wire = None;
                self.status = format!("框选完成：已选择 {} 个元件", self.selected.len());
                self.selection_drag_start = None;
            }
        }
        let mut wire_clicked = None;
        let mut wire_remove = None;
        for (index, w) in self.circuit.wires.iter().enumerate() {
            let a = self.circuit.nodes.iter().find(|n| n.id == w.from);
            let b = self.circuit.nodes.iter().find(|n| n.id == w.to);
            if let (Some(a), Some(b)) = (a, b) {
                let size = Self::node_size(a.kind) * z;
                let p1 = Pos2::new(
                    origin.x + a.pos.x * z + size.x,
                    origin.y + a.pos.y * z + size.y / 2.,
                );
                let p2 = Pos2::new(
                    origin.x + b.pos.x * z,
                    origin.y + b.pos.y * z + (15. + w.input as f32 * 20.) * z,
                );
                let m = (p1.x + p2.x) / 2.;
                let points = [p1, Pos2::new(m, p1.y), Pos2::new(m, p2.y), p2];
                let selected = self.selected_wire == Some(index);
                let bus = a.width.max(1);
                let base = if selected {
                    4.0_f32
                } else if a.value {
                    3.0_f32
                } else {
                    2.0_f32
                };
                p.line(
                    points.to_vec(),
                    Stroke::new(
                        (base + if bus > 1 { 1.5 } else { 0. }) * z.clamp(0.7, 1.4),
                        if selected {
                            Color32::from_rgb(255, 100, 100)
                        } else if a.value {
                            Color32::YELLOW
                        } else {
                            Color32::from_gray(95)
                        },
                    ),
                );
                if bus > 1 {
                    let badge = Pos2::new(m + 4. * z, (p1.y + p2.y) / 2.);
                    p.text(
                        badge,
                        Align2::LEFT_CENTER,
                        format!("/{bus}"),
                        FontId::proportional((10. * z).clamp(7., 16.)),
                        Color32::from_rgb(120, 190, 255),
                    );
                }
                for segment in 0..3 {
                    let hit = Rect::from_two_pos(points[segment], points[segment + 1]).expand(6.);
                    let resp =
                        ui.interact(hit, egui::Id::new(("wire", index, segment)), Sense::click());
                    if resp.clicked() {
                        wire_clicked = Some(index)
                    }
                    if resp.secondary_clicked() {
                        wire_remove = Some(index)
                    }
                }
            }
        }
        if let Some(index) = wire_clicked {
            self.selected.clear();
            self.selected_wire = Some(index);
            self.status = format!("已选择线缆 #{}；Delete 删除", index + 1)
        }
        if let Some(index) = wire_remove {
            self.save_undo();
            self.circuit.wires.remove(index);
            self.selected_wire = None;
            self.status = "已删除线缆，可按 Ctrl+Z 撤销".into()
        }
        let displayed_buses = self.circuit.evaluate_buses().unwrap_or_default();
        let (mut clicked, mut remove, mut toggle, mut target) = (None, None, None, None);
        let mut drag_start = false;
        for n in &mut self.circuit.nodes {
            let r = Rect::from_min_size(
                Pos2::new(origin.x + n.pos.x * z, origin.y + n.pos.y * z),
                Self::node_size(n.kind) * z,
            );
            let resp = ui.interact(r, egui::Id::new(("node", n.id)), Sense::click_and_drag());
            if resp.drag_started() {
                drag_start = true
            }
            if resp.dragged() {
                n.pos += resp.drag_delta() / z
            }
            if resp.clicked() {
                clicked = Some(n.id)
            }
            if resp.secondary_clicked() {
                remove = Some(n.id)
            }
            let sel = self.selected.contains(&n.id);
            let known = n.logic.as_bool();
            p.rect_filled(
                r,
                7. * z,
                if known == Some(true) {
                    Color32::from_rgb(30, 115, 75)
                } else {
                    Color32::from_rgb(48, 55, 68)
                },
            );
            let logic_color = match n.logic {
                crate::logic::Logic4::One => Color32::YELLOW,
                crate::logic::Logic4::Zero => Color32::LIGHT_BLUE,
                crate::logic::Logic4::X => Color32::from_rgb(255, 90, 180),
                crate::logic::Logic4::Z => Color32::GRAY,
            };
            p.rect_stroke(
                r,
                7. * z,
                Stroke::new(
                    (if sel { 3.5_f32 } else { 2.0_f32 }) * z.clamp(0.7, 1.4),
                    if sel { Color32::WHITE } else { logic_color },
                ),
                StrokeKind::Inside,
            );
            let label_pos = if n.kind == GateKind::Input {
                Pos2::new(r.left() + 34. * z, r.center().y)
            } else {
                r.center()
            };
            let title = if n.label.is_empty() {
                n.kind.name()
            } else {
                &n.label
            };
            p.text(
                label_pos,
                Align2::CENTER_CENTER,
                format!(
                    "{}\n#{} [{}]",
                    title,
                    n.id,
                    displayed_buses
                        .get(&n.id)
                        .map(LogicBus::display_value)
                        .unwrap_or_else(|| n.logic.symbol().into())
                ),
                FontId::proportional((12. * z).clamp(8., 23.)),
                Color32::WHITE,
            );
            if n.kind == GateKind::Input {
                let button = Rect::from_center_size(
                    Pos2::new(r.right() - 15. * z, r.center().y),
                    Vec2::new(24., 30.) * z,
                );
                p.rect_filled(
                    button,
                    5. * z,
                    if n.value {
                        Color32::from_rgb(40, 190, 105)
                    } else {
                        Color32::from_gray(30)
                    },
                );
                p.rect_stroke(
                    button,
                    5. * z,
                    Stroke::new(1.5_f32 * z, Color32::LIGHT_GRAY),
                    StrokeKind::Inside,
                );
                p.text(
                    button.center(),
                    Align2::CENTER_CENTER,
                    if n.value { "1" } else { "0" },
                    FontId::proportional((16. * z).clamp(8., 28.)),
                    Color32::WHITE,
                );
                if ui
                    .interact(button, egui::Id::new(("switch", n.id)), Sense::click())
                    .clicked()
                {
                    toggle = Some(n.id)
                }
            }
            let out = Pos2::new(r.right(), r.center().y);
            p.circle_filled(out, 6. * z, Color32::from_rgb(90, 180, 255));
            if ui
                .interact(
                    Rect::from_center_size(out, Vec2::splat(18. * z.max(0.7))),
                    egui::Id::new(("out", n.id)),
                    Sense::click(),
                )
                .clicked()
            {
                self.wiring = Some(n.id);
                self.status = format!("已选择 #{} 输出", n.id)
            }
            for i in 0..n.kind.inputs() {
                let q = Pos2::new(r.left(), r.top() + (15. + i as f32 * 20.) * z);
                let port = n.kind.input_name(i);
                let label = Rect::from_min_max(
                    Pos2::new(q.x - 31. * z, q.y - 7. * z),
                    Pos2::new(q.x - 8. * z, q.y + 7. * z),
                );
                p.rect_filled(label, 2. * z, Color32::from_rgb(27, 31, 39));
                p.text(
                    Pos2::new(q.x - 10. * z, q.y),
                    Align2::RIGHT_CENTER,
                    port,
                    FontId::proportional((9. * z).clamp(7., 18.)),
                    Color32::from_rgb(255, 185, 110),
                );
                p.circle_filled(q, 6. * z, Color32::from_rgb(255, 150, 75));
                if ui
                    .interact(
                        Rect::from_center_size(q, Vec2::splat(18. * z.max(0.7))),
                        egui::Id::new(("in", n.id, i)),
                        Sense::click(),
                    )
                    .clicked()
                {
                    target = Some((n.id, i))
                }
            }
        }
        if drag_start {
            self.save_undo()
        }
        if let Some(id) = clicked {
            self.selected_wire = None;
            let multi = ui.input(|i| i.modifiers.command || i.modifiers.ctrl);
            if multi {
                if !self.selected.insert(id) {
                    self.selected.remove(&id);
                }
            } else {
                self.selected.clear();
                self.selected.insert(id);
            }
        }
        if let Some(id) = toggle {
            self.save_undo();
            if let Some(n) = self.circuit.nodes.iter_mut().find(|n| n.id == id) {
                n.value = !n.value
            }
        }
        if let Some((to, input)) = target
            && let Some(from) = self.wiring.take()
        {
            self.save_undo();
            self.status = self
                .circuit
                .connect(from, to, input)
                .map(|_| format!("已连接 #{from} → #{to}"))
                .unwrap_or_else(|e| e.into())
        }
        if let Some(id) = remove {
            self.selected.clear();
            self.selected.insert(id);
            self.delete_selected()
        }
        if response.clicked()
            && wire_clicked.is_none()
            && let Some(q) = response.interact_pointer_pos()
        {
            let local = Pos2::new((q.x - origin.x) / z, (q.y - origin.y) / z);
            if !self
                .circuit
                .nodes
                .iter()
                .any(|n| Rect::from_min_size(n.pos, Self::node_size(n.kind)).contains(local))
            {
                if self.selection_tool {
                    let additive = ui.input(|input| {
                        input.modifiers.command || input.modifiers.ctrl || input.modifiers.shift
                    });
                    if !additive {
                        self.selected.clear();
                        self.selected_wire = None;
                    }
                    self.status = "已点击空白画布".into();
                } else {
                    self.save_undo();
                    let id = self
                        .circuit
                        .add(self.tool, local - Self::node_size(self.tool) / 2.);
                    self.selected.clear();
                    self.selected_wire = None;
                    self.selected.insert(id);
                    self.status = format!("已放置 {} #{id}", self.tool.name())
                }
            }
        }
        self.circuit.evaluate();
    }
    fn draw_trace(
        ui: &mut egui::Ui,
        label: String,
        samples: &VecDeque<LogicBus>,
        visible: usize,
        width: f32,
        height: f32,
        step_seconds: f32,
    ) {
        let (resp, p) = ui.allocate_painter(Vec2::new(width, height), Sense::hover());
        let r = resp.rect;
        p.rect_filled(r, 3., Color32::from_gray(24));
        let latest = samples
            .back()
            .map(LogicBus::display_value)
            .unwrap_or_else(|| "Z".into());
        p.text(
            Pos2::new(r.left() + 7., r.top() + height * 0.45),
            Align2::LEFT_CENTER,
            format!("{label}\n{latest}"),
            FontId::proportional(12.),
            Color32::LIGHT_GRAY,
        );
        let plot = Rect::from_min_max(
            Pos2::new(r.left() + 100., r.top() + 6.),
            Pos2::new(r.right() - 7., r.bottom() - 18.),
        );
        for tick in 0..=4 {
            let x = plot.left() + plot.width() * tick as f32 / 4.;
            p.line_segment(
                [Pos2::new(x, plot.top()), Pos2::new(x, plot.bottom() + 4.)],
                Stroke::new(1.0_f32, Color32::from_gray(48)),
            );
            let shown = visible.min(samples.len()).max(1);
            let total = shown.saturating_sub(1) as f32 * step_seconds;
            let start = samples.len().saturating_sub(shown) as f32 * step_seconds;
            let t = start + total * tick as f32 / 4.;
            p.text(
                Pos2::new(x, plot.bottom() + 6.),
                Align2::CENTER_TOP,
                format!("{t:.1}s"),
                FontId::proportional(10.),
                Color32::GRAY,
            );
        }
        let values: Vec<_> = samples
            .iter()
            .skip(samples.len().saturating_sub(visible))
            .collect();
        if values.len() < 2 {
            return;
        }
        let step = plot.width() / (visible - 1).max(1) as f32;
        let offset = (visible - values.len()) as f32 * step;
        let x_at = |i| plot.left() + offset + i as f32 * step;
        if values[0].width() == 1 {
            let level = |v| match v {
                Logic4::One => plot.top() + 5.,
                Logic4::Zero => plot.bottom() - 5.,
                Logic4::X => plot.center().y - 3.,
                Logic4::Z => plot.center().y + 6.,
            };
            let color = |v| match v {
                Logic4::One | Logic4::Zero => Color32::from_rgb(90, 220, 145),
                Logic4::X => Color32::from_rgb(255, 90, 180),
                Logic4::Z => Color32::GRAY,
            };
            for i in 0..values.len() - 1 {
                let a = values[i].bit(0);
                let b = values[i + 1].bit(0);
                let x1 = x_at(i);
                let x2 = x_at(i + 1);
                p.line_segment(
                    [Pos2::new(x1, level(a)), Pos2::new(x2, level(a))],
                    Stroke::new(2.0_f32, color(a)),
                );
                if a != b {
                    p.line_segment(
                        [Pos2::new(x2, level(a)), Pos2::new(x2, level(b))],
                        Stroke::new(1.0_f32, color(b)),
                    );
                    if matches!(b, Logic4::X | Logic4::Z) {
                        p.text(
                            Pos2::new(x2 + 2., level(b)),
                            Align2::LEFT_CENTER,
                            b.symbol(),
                            FontId::proportional(9.),
                            color(b),
                        );
                    }
                }
            }
        } else {
            let top = plot.top() + 7.;
            let bottom = plot.bottom() - 7.;
            let mut start = 0;
            for i in 1..=values.len() {
                if i == values.len() || values[i] != values[start] {
                    let x1 = x_at(start);
                    let x2 = x_at(i.min(values.len() - 1));
                    let color = if values[start].0.contains(&Logic4::X) {
                        Color32::from_rgb(255, 90, 180)
                    } else if values[start].0.iter().all(|v| *v == Logic4::Z) {
                        Color32::GRAY
                    } else {
                        Color32::from_rgb(90, 180, 255)
                    };
                    p.line_segment(
                        [Pos2::new(x1, top), Pos2::new(x2, bottom)],
                        Stroke::new(1.0_f32, color),
                    );
                    p.line_segment(
                        [Pos2::new(x1, bottom), Pos2::new(x2, top)],
                        Stroke::new(1.0_f32, color),
                    );
                    if x2 - x1 > 26. {
                        p.text(
                            Pos2::new((x1 + x2) / 2., plot.center().y),
                            Align2::CENTER_CENTER,
                            values[start].display_value(),
                            FontId::proportional(10.),
                            color,
                        );
                    }
                    start = i;
                }
            }
        }
    }
    fn mini_wave_window(&mut self, ctx: &egui::Context) {
        let mut open = self.mini_wave;
        egui::Window::new("实时波形监视器")
            .open(&mut open)
            .default_pos(Pos2::new(185., 470.))
            .default_size(Vec2::new(560., 220.))
            .resizable(true)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label("时间跨度");
                    ui.add(
                        egui::Slider::new(&mut self.mini_span_secs, 0.4..=160.)
                            .logarithmic(true)
                            .suffix(" s"),
                    );
                    if ui.small_button("−").clicked() {
                        self.mini_span_secs = (self.mini_span_secs * 1.5).min(160.)
                    }
                    if ui.small_button("+").clicked() {
                        self.mini_span_secs = (self.mini_span_secs / 1.5).max(0.4)
                    }
                    if ui
                        .button(if self.paused { "继续" } else { "暂停" })
                        .clicked()
                    {
                        self.paused = !self.paused
                    }
                });
                ui.small("选择元件可筛选信号；时间轴从 0 秒开始");
                let visible = Self::samples_for(self.mini_span_secs);
                let nodes: Vec<_> = self
                    .circuit
                    .nodes
                    .iter()
                    .filter(|n| self.selected.is_empty() || self.selected.contains(&n.id))
                    .take(5)
                    .collect();
                egui::ScrollArea::vertical().show(ui, |ui| {
                    let width = ui.available_width().max(300.);
                    for n in nodes {
                        if let Some(s) = self.waves.get(&n.id) {
                            Self::draw_trace(
                                ui,
                                format!("{} #{}", n.kind.name(), n.id),
                                s,
                                visible,
                                width,
                                58.,
                                SAMPLE_MS as f32 / 1000.,
                            )
                        }
                    }
                });
            });
        self.mini_wave = open;
    }
    fn cpu_debugger(&mut self, ui: &mut egui::Ui) {
        ui.separator();
        ui.horizontal(|ui| {
            ui.heading("HiRISC-16 调试器");
            let state = match &self.cpu.stop {
                CpuStop::Running if self.cpu_running => "运行中",
                CpuStop::Running => "已暂停",
                CpuStop::Halted => "HALT 停机",
                CpuStop::Fault(_) => "故障",
            };
            ui.label(format!(
                "状态：{state} · 周期 {} · PC 0x{:04X}",
                self.cpu.cycles, self.cpu.pc
            ));
        });
        ui.horizontal(|ui| {
            if ui.button("装载并复位 CPU").clicked() {
                self.load_assembly_into_cpu();
            }
            if ui.button("复位").clicked() {
                self.cpu.reset();
                self.cpu_running = false;
                self.assembly_diagnostics = "CPU 已复位；程序存储器内容保持不变".into();
            }
            if ui
                .add_enabled(
                    self.cpu.stop == CpuStop::Running && !self.cpu_running,
                    egui::Button::new("单步"),
                )
                .clicked()
            {
                self.step_cpu();
            }
            if ui
                .add_enabled(
                    self.cpu.stop == CpuStop::Running,
                    egui::Button::new(if self.cpu_running {
                        "暂停"
                    } else {
                        "连续运行"
                    }),
                )
                .clicked()
            {
                self.cpu_running = !self.cpu_running;
                self.cpu_last_tick = Instant::now();
            }
            ui.label("速度");
            ui.add(
                egui::DragValue::new(&mut self.cpu_hz)
                    .range(1.0..=10_000.0)
                    .suffix(" 指令/s")
                    .speed(1.),
            );
            if ui.button("导出执行 VCD…").clicked() {
                self.export_cpu_vcd();
            }
            if ui.button("导入设备配置…").clicked() {
                self.import_device_bus();
            }
            if ui.button("导出设备配置…").clicked() {
                self.export_device_bus();
            }
        });
        ui.horizontal(|ui| {
            ui.label("断点地址");
            let response = ui.add(
                egui::TextEdit::singleline(&mut self.cpu_breakpoint_text)
                    .desired_width(90.)
                    .hint_text("0x0004"),
            );
            if ui.button("添加").clicked()
                || (response.lost_focus() && ui.input(|input| input.key_pressed(Key::Enter)))
            {
                self.add_cpu_breakpoint();
            }
            let mut remove = None;
            let mut breakpoints: Vec<_> = self.cpu_breakpoints.iter().copied().collect();
            breakpoints.sort_unstable();
            for address in breakpoints {
                if ui.small_button(format!("0x{address:04X} ×")).clicked() {
                    remove = Some(address);
                }
            }
            if let Some(address) = remove {
                self.cpu_breakpoints.remove(&address);
            }
            if ui.small_button("清除全部").clicked() {
                self.cpu_breakpoints.clear();
            }
        });
        if let CpuStop::Fault(message) = &self.cpu.stop {
            ui.colored_label(Color32::LIGHT_RED, format!("CPU 故障：{message}"));
        }
        ui.group(|ui| {
            ui.heading("MMIO 外设");
            ui.horizontal_wrapped(|ui| {
                for device in &self.cpu.devices.devices {
                    let end = device
                        .base
                        .saturating_add(device.model.register_count().saturating_sub(1));
                    ui.group(|ui| {
                        ui.label(format!(
                            "{} · {} · 0x{:04X}～0x{end:04X}",
                            device.name, device.id, device.base
                        ));
                        match &device.model {
                            DeviceModel::Gpio {
                                width,
                                value,
                                direction,
                            } => {
                                ui.horizontal(|ui| {
                                    for bit in (0..*width).rev() {
                                        let on = value & (1 << bit) != 0;
                                        let output = direction & (1 << bit) != 0;
                                        let (rect, _) = ui.allocate_exact_size(
                                            Vec2::splat(19.),
                                            Sense::hover(),
                                        );
                                        ui.painter().circle_filled(
                                            rect.center(),
                                            7.,
                                            if on {
                                                Color32::from_rgb(255, 70, 45)
                                            } else {
                                                Color32::from_gray(45)
                                            },
                                        );
                                        ui.painter().circle_stroke(
                                            rect.center(),
                                            7.,
                                            Stroke::new(
                                                1.0_f32,
                                                if output {
                                                    Color32::YELLOW
                                                } else {
                                                    Color32::GRAY
                                                },
                                            ),
                                        );
                                    }
                                });
                                ui.small(format!(
                                    "值 0x{value:04X} · 方向 0x{direction:04X}（黄圈=输出）"
                                ));
                            }
                            DeviceModel::TextDisplay { columns, cells } => {
                                let text: String = (0..*columns as usize)
                                    .map(|index| {
                                        let byte = cells.get(index).copied().unwrap_or(b' ');
                                        if byte.is_ascii_graphic() || byte == b' ' {
                                            byte as char
                                        } else {
                                            '·'
                                        }
                                    })
                                    .collect();
                                egui::Frame::new()
                                    .fill(Color32::from_rgb(5, 22, 10))
                                    .stroke(Stroke::new(1.0_f32, Color32::DARK_GREEN))
                                    .inner_margin(8.)
                                    .show(ui, |ui| {
                                        ui.label(
                                            egui::RichText::new(text)
                                                .monospace()
                                                .size(20.)
                                                .color(Color32::from_rgb(100, 255, 125)),
                                        );
                                    });
                            }
                            DeviceModel::Timer {
                                counter,
                                compare,
                                control,
                                pending,
                            } => {
                                ui.monospace(format!(
                                    "计数 {counter} / 比较 {compare} · 控制 0b{control:02b} · pending={pending}"
                                ));
                            }
                            DeviceModel::Uart { rx, tx } => {
                                let output: String = tx
                                    .iter()
                                    .map(|byte| {
                                        if byte.is_ascii_graphic() || *byte == b' ' {
                                            *byte as char
                                        } else {
                                            '·'
                                        }
                                    })
                                    .collect();
                                ui.monospace(format!("RX 等待 {} 字节 · TX：{output}", rx.len()));
                            }
                        }
                    });
                }
            });
            ui.small("默认映射：GPIO 数据/方向 0xE0/0xE1；16 字符显示器 0xF0～0xFF。LD/ST 自动路由到映射设备。");
        });
        ui.columns(2, |columns| {
            columns[0].heading("寄存器");
            egui::Grid::new("cpu_registers")
                .num_columns(4)
                .striped(true)
                .show(&mut columns[0], |ui| {
                    for index in 0..16 {
                        ui.monospace(format!("R{index:<2}"));
                        ui.monospace(format!("0x{:04X}", self.cpu.registers[index]));
                        if index % 2 == 1 {
                            ui.end_row();
                        }
                    }
                });
            columns[0].horizontal(|ui| {
                ui.label("内存起始");
                ui.add(
                    egui::DragValue::new(&mut self.cpu_memory_address)
                        .range(0..=self.cpu.memory.len().saturating_sub(8))
                        .hexadecimal(4, false, true),
                );
            });
            egui::Grid::new("cpu_memory")
                .num_columns(4)
                .striped(true)
                .show(&mut columns[0], |ui| {
                    for offset in 0..8 {
                        let address = self.cpu_memory_address + offset;
                        ui.monospace(format!("{address:04X}:"));
                        ui.monospace(format!("{:04X}", self.cpu.memory[address]));
                        if offset % 2 == 1 {
                            ui.end_row();
                        }
                    }
                });
            columns[1].heading("最近执行");
            egui::ScrollArea::vertical()
                .id_salt("cpu_trace")
                .max_height(180.)
                .stick_to_bottom(true)
                .show(&mut columns[1], |ui| {
                    for trace in self.cpu.trace.iter().rev().take(64).rev() {
                        let mut effects = Vec::new();
                        if let Some((register, value)) = trace.register_write {
                            effects.push(format!("R{register}=0x{value:04X}"));
                        }
                        if let Some((address, value)) = trace.memory_write {
                            effects.push(format!("M[0x{address:04X}]=0x{value:04X}"));
                        }
                        if let Some(access) = &trace.device_access {
                            effects.push(format!(
                                "{} {}[0x{:04X}]=0x{:04X}",
                                if access.write { "写" } else { "读" },
                                access.device_id,
                                access.address,
                                access.value
                            ));
                        }
                        let effects = if effects.is_empty() {
                            String::new()
                        } else {
                            format!(" → {}", effects.join(" · "))
                        };
                        ui.monospace(format!(
                            "{:>8}  {:04X}  {:04X}  {}{}",
                            trace.cycle, trace.pc, trace.instruction, trace.disassembly, effects
                        ));
                    }
                });
        });
        ui.label("PC 执行时间线（最近 128 个周期）");
        let (response, painter) =
            ui.allocate_painter(Vec2::new(ui.available_width(), 90.), Sense::hover());
        let rect = response.rect;
        painter.rect_filled(rect, 3., Color32::from_gray(18));
        let traces: Vec<_> = self.cpu.trace.iter().rev().take(128).rev().collect();
        if traces.len() > 1 {
            let min_pc = traces.iter().map(|trace| trace.pc).min().unwrap() as f32;
            let max_pc = traces.iter().map(|trace| trace.pc).max().unwrap() as f32;
            let range = (max_pc - min_pc).max(1.);
            let points: Vec<_> = traces
                .iter()
                .enumerate()
                .map(|(index, trace)| {
                    Pos2::new(
                        egui::lerp(
                            rect.left()..=rect.right(),
                            index as f32 / (traces.len() - 1) as f32,
                        ),
                        egui::lerp(
                            rect.bottom()..=rect.top(),
                            (trace.pc as f32 - min_pc) / range,
                        ),
                    )
                })
                .collect();
            painter.add(egui::Shape::line(
                points,
                Stroke::new(1.5_f32, Color32::LIGHT_GREEN),
            ));
            painter.text(
                rect.left_top() + Vec2::splat(4.),
                Align2::LEFT_TOP,
                format!("PC 0x{:04X}…0x{:04X}", min_pc as u16, max_pc as u16),
                FontId::monospace(11.),
                Color32::GRAY,
            );
        } else {
            painter.text(
                rect.center(),
                Align2::CENTER_CENTER,
                "执行后在此显示 PC 轨迹",
                FontId::proportional(13.),
                Color32::GRAY,
            );
        }
    }
    fn assembly_editor(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default().show(ctx, |ui| {
            egui::ScrollArea::vertical()
                .id_salt("assembly_and_cpu")
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.heading("汇编与程序镜像");
                        ui.separator();
                        ui.label(format!(
                            "ISA：{} · {} bit · {} 个寄存器",
                            self.assembly_isa.name,
                            self.assembly_isa.word_bits,
                            self.assembly_isa.registers.len()
                        ));
                        if ui.button("加载 ISA…").clicked() {
                            self.load_isa_definition()
                        }
                    });
                    ui.horizontal(|ui| {
                        if ui.button("打开源文件…").clicked() {
                            self.open_assembly_source()
                        }
                        if ui.button("保存源文件…").clicked() {
                            self.save_assembly_source()
                        }
                        if ui.button("▶ 汇编").clicked() {
                            self.assemble_source();
                        }
                        if ui.button("导出 HEX/BIN…").clicked() {
                            self.export_assembly_image()
                        }
                        if ui.button("写入选中 ROM/RAM").clicked() {
                            self.load_assembly_into_memory()
                        }
                    });
                    ui.separator();
                    ui.columns(2, |columns| {
                        columns[0].heading("源代码");
                        columns[0].add(
                            egui::TextEdit::multiline(&mut self.assembly_source)
                                .font(egui::TextStyle::Monospace)
                                .code_editor()
                                .desired_rows(20)
                                .desired_width(f32::INFINITY),
                        );
                        columns[1].heading("机器码与清单");
                        egui::ScrollArea::vertical()
                            .id_salt("assembly_listing")
                            .max_height(300.)
                            .show(&mut columns[1], |ui| {
                                if self.assembly_listing.is_empty() {
                                    ui.monospace("点击“汇编”生成地址、机器码和符号表。")
                                } else {
                                    ui.add(
                                        egui::TextEdit::multiline(&mut self.assembly_listing)
                                            .font(egui::TextStyle::Monospace)
                                            .desired_width(f32::INFINITY)
                                            .interactive(false),
                                    )
                                };
                            });
                        columns[1].separator();
                        columns[1].heading("诊断");
                        columns[1].add(
                            egui::TextEdit::multiline(&mut self.assembly_diagnostics)
                                .font(egui::TextStyle::Monospace)
                                .desired_rows(4)
                                .interactive(false),
                        );
                        columns[1].separator();
                        columns[1].collapsing("当前 ISA 指令参考", |ui| {
                            for instruction in &self.assembly_isa.instructions {
                                let operands = instruction
                                    .operands
                                    .iter()
                                    .map(|operand| operand.name.as_str())
                                    .collect::<Vec<_>>()
                                    .join(", ");
                                ui.monospace(format!("{:<8} {}", instruction.mnemonic, operands));
                            }
                            ui.separator();
                            ui.monospace("伪指令：.org 地址　.word 数值");
                            ui.monospace("注释：; 或 //　标签：name:");
                        });
                    });
                    self.cpu_debugger(ui);
                });
        });
    }
    fn about_page(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default().show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.vertical_centered(|ui| {
                    ui.add_space(20.);
                    ui.heading(egui::RichText::new("HiFPGA").size(34.));
                    ui.label(
                        egui::RichText::new(format!("版本 {}", env!("CARGO_PKG_VERSION")))
                            .monospace()
                            .color(Color32::LIGHT_GREEN),
                    );
                    ui.label("Rust 2024 数字系统与软件 FPGA 模拟仿真平台");
                    ui.add_space(10.);
                });
                ui.separator();
                ui.columns(2, |columns| {
                    columns[0].heading("当前能力");
                    for item in [
                        "四态、多位总线、延迟与确定性事件仿真",
                        "组合逻辑、时序逻辑、ROM/RAM 与层次模块",
                        "撤销重做、连线选择、缩放和属性编辑",
                        "动态波形与可配置 0→T 静态分析",
                        "HiRISC-16 汇编、CPU 调试、断点与程序装载",
                        "MMIO、GPIO/LED、字符显示器、定时器与 UART 模型",
                    ] {
                        columns[0].label(format!("• {item}"));
                    }
                    columns[1].heading("互操作格式");
                    egui::Grid::new("about_formats")
                        .striped(true)
                        .show(&mut columns[1], |ui| {
                            for (format, purpose) in [
                                (".hifpga JSON", "完整电路工程"),
                                ("层次 JSON", "模块化网表"),
                                ("SystemVerilog", "结构化 HDL 导出"),
                                ("VCD", "逻辑与 CPU 波形"),
                                ("SVG", "矢量电路图"),
                                ("HEX / BIN", "存储器与程序镜像"),
                            ] {
                                ui.monospace(format);
                                ui.label(purpose);
                                ui.end_row();
                            }
                        });
                });
                ui.add_space(12.);
                ui.group(|ui| {
                    ui.heading("构建信息");
                    ui.monospace(format!("软件版本：{}", env!("CARGO_PKG_VERSION")));
                    ui.monospace("Rust Edition：2024");
                    ui.monospace(format!(
                        "构建模式：{}",
                        if cfg!(debug_assertions) {
                            "debug"
                        } else {
                            "release"
                        }
                    ));
                    ui.monospace("项目格式：hifpga-project v5");
                    ui.monospace("ISA 格式：hifpga-isa v1");
                    ui.monospace("设备总线：hifpga-device-bus v1");
                });
                ui.add_space(12.);
                ui.label(
                    "本版本用于数字逻辑、运行时 FPGA 资源分配、CPU/SoC 与外设联动研究。详细操作、文件格式和实验示例请查看项目 README.md 与 examples/ 目录。",
                );
            });
        });
    }
    fn waveform(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.heading("逻辑分析仪");
                ui.selectable_value(&mut self.wave_mode, WaveMode::Dynamic, "动态采样");
                ui.selectable_value(&mut self.wave_mode, WaveMode::Static, "静态计算");
                if ui
                    .button(if self.paused {
                        "▶ 继续"
                    } else {
                        "⏸ 暂停"
                    })
                    .clicked()
                {
                    self.paused = !self.paused
                }
                if ui.button("清除").clicked() {
                    self.waves.clear();
                    self.static_waves.clear()
                }
            });
            if self.wave_mode == WaveMode::Static {
                ui.horizontal(|ui| {
                    ui.label("仿真终止时间");
                    ui.add(
                        egui::DragValue::new(&mut self.static_duration)
                            .range(0.1..=86400.)
                            .speed(10.)
                            .suffix(" s"),
                    );
                    if ui.button("▶ 直接计算 0 → T").clicked() {
                        self.calculate_static()
                    }
                    if ui.button("显示完整波形").clicked() {
                        self.wave_span_secs = self.static_duration
                    }
                });
                ui.small("离线计算 2000 个时间点；开关保持当前值，时钟源周期为 1 秒。 ");
            } else {
                ui.label(format!(
                    "实时采样周期 {} ms；时间轴从首次采样的 0 秒开始。",
                    SAMPLE_MS
                ));
            }
            ui.horizontal(|ui| {
                let max_span = if self.wave_mode == WaveMode::Static {
                    self.static_duration.max(0.4)
                } else {
                    160.
                };
                ui.label("显示时间");
                ui.add(
                    egui::Slider::new(&mut self.wave_span_secs, 0.4..=max_span)
                        .logarithmic(true)
                        .suffix(" s"),
                );
                if ui.button("− 缩小").clicked() {
                    self.wave_span_secs = (self.wave_span_secs * 1.5).min(max_span)
                }
                if ui.button("+ 放大").clicked() {
                    self.wave_span_secs = (self.wave_span_secs / 1.5).max(0.4)
                }
                if ui.button("完整记录").clicked() {
                    self.wave_span_secs = if self.wave_mode == WaveMode::Static {
                        self.static_duration
                    } else {
                        self.recorded_secs().max(0.4)
                    }
                }
            });
            ui.separator();
            if self.circuit.nodes.is_empty() {
                ui.label("暂无信号");
                return;
            }
            let width = ui.available_width().max(300.);
            let static_mode = self.wave_mode == WaveMode::Static;
            let step = if static_mode {
                self.static_duration / (SAMPLES - 1) as f32
            } else {
                SAMPLE_MS as f32 / 1000.
            };
            let visible = if static_mode {
                ((self.wave_span_secs / step).round() as usize).clamp(2, SAMPLES)
            } else {
                Self::samples_for(self.wave_span_secs)
            };
            let source = if static_mode {
                &self.static_waves
            } else {
                &self.waves
            };
            if static_mode && source.is_empty() {
                ui.label("请设置终止时间并点击“直接计算 0 → T”。");
                return;
            }
            egui::ScrollArea::vertical().show(ui, |ui| {
                for n in &self.circuit.nodes {
                    if let Some(s) = source.get(&n.id) {
                        Self::draw_trace(
                            ui,
                            format!("{} #{} [{}bit]", n.kind.name(), n.id, n.width),
                            s,
                            visible,
                            width,
                            76.,
                            step,
                        )
                    }
                }
            });
        });
    }
}

impl eframe::App for FpgaApp {
    fn update(&mut self, ctx: &egui::Context, _: &mut eframe::Frame) {
        self.shortcuts(ctx);
        self.tick_cpu();
        self.circuit.evaluate();
        self.sample();
        self.top(ctx);
        match self.tab {
            Tab::Editor => self.editor(ctx),
            Tab::Wave => self.waveform(ctx),
            Tab::Assembly => self.assembly_editor(ctx),
            Tab::About => self.about_page(ctx),
        }
        self.hierarchy_simulator_window(ctx);
        self.hierarchy_wave_window(ctx);
        self.hierarchy_structure_window(ctx);
        self.hierarchy_edit_window(ctx);
        self.hierarchy_resource_window(ctx);
        egui::TopBottomPanel::bottom("status").show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.label(&self.status);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(format!(
                        "元件 {} · 连线 {} · 撤销记录 {}",
                        self.circuit.nodes.len(),
                        self.circuit.wires.len(),
                        self.undo.len()
                    ));
                });
            });
        });
        ctx.request_repaint_after(Duration::from_millis(30));
    }
}

fn install_chinese_font(ctx: &egui::Context) -> bool {
    let mut paths = vec![
        PathBuf::from("/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc"),
        PathBuf::from("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"),
        PathBuf::from("/usr/share/fonts/WindowsFonts/msyh.ttc"),
        PathBuf::from("C:/Windows/Fonts/msyh.ttc"),
        PathBuf::from("/System/Library/Fonts/PingFang.ttc"),
    ];
    if let Some(h) = std::env::var_os("HOME") {
        paths.insert(
            0,
            Path::new(&h).join(".local/share/fonts/LXGWWenKaiGBScreenNerdFont-Regular.ttf"),
        )
    }
    let Some(bytes) = paths.iter().find_map(|p| std::fs::read(p).ok()) else {
        return false;
    };
    let mut f = FontDefinitions::default();
    f.font_data
        .insert("cjk".into(), FontData::from_owned(bytes).into());
    for family in [FontFamily::Proportional, FontFamily::Monospace] {
        f.families
            .entry(family)
            .or_default()
            .insert(0, "cjk".into())
    }
    ctx.set_fonts(f);
    true
}

#[cfg(test)]
mod tests {
    use super::selection_matches;
    use egui::{Pos2, Rect};

    #[test]
    fn left_to_right_selection_requires_full_containment() {
        let node = Rect::from_min_max(Pos2::new(10., 10.), Pos2::new(30., 30.));
        let enclosing = Rect::from_min_max(Pos2::ZERO, Pos2::new(40., 40.));
        let partial = Rect::from_min_max(Pos2::ZERO, Pos2::new(20., 20.));
        assert!(selection_matches(node, enclosing, false));
        assert!(!selection_matches(node, partial, false));
    }

    #[test]
    fn right_to_left_crossing_selection_accepts_intersection() {
        let node = Rect::from_min_max(Pos2::new(10., 10.), Pos2::new(30., 30.));
        let partial = Rect::from_min_max(Pos2::ZERO, Pos2::new(20., 20.));
        let separate = Rect::from_min_max(Pos2::new(40., 40.), Pos2::new(50., 50.));
        assert!(selection_matches(node, partial, true));
        assert!(!selection_matches(node, separate, true));
    }
}
