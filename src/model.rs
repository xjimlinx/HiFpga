use crate::logic::{Logic4, LogicBus};
use crate::simulator::{GateOp, Simulator};
use egui::Pos2;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

pub type NodeId = u64;
fn default_width() -> u16 {
    1
}
fn default_clock_period_ms() -> u64 {
    1_000
}
fn default_address_width() -> u8 {
    4
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum GateKind {
    Input,
    Const0,
    Const1,
    Constant,
    Clock,
    Output,
    Buffer,
    Not,
    And,
    Nand,
    Or,
    Nor,
    Xor,
    Xnor,
    Equal,
    Majority,
    Mux2,
    BitSelect,
    BusSlice,
    BusConcat,
    Rom,
    Ram,
    Dff,
    Tff,
    Jkff,
    SrLatch,
}

impl GateKind {
    pub const ALL: [Self; 26] = [
        Self::Input,
        Self::Const0,
        Self::Const1,
        Self::Constant,
        Self::Clock,
        Self::Output,
        Self::Buffer,
        Self::Not,
        Self::And,
        Self::Nand,
        Self::Or,
        Self::Nor,
        Self::Xor,
        Self::Xnor,
        Self::Equal,
        Self::Majority,
        Self::Mux2,
        Self::BitSelect,
        Self::BusSlice,
        Self::BusConcat,
        Self::Rom,
        Self::Ram,
        Self::Dff,
        Self::Tff,
        Self::Jkff,
        Self::SrLatch,
    ];
    pub fn category(self) -> &'static str {
        match self {
            Self::Input
            | Self::Const0
            | Self::Const1
            | Self::Constant
            | Self::Clock
            | Self::Output => "输入 / 输出",
            Self::Rom | Self::Ram => "存储器",
            Self::Dff | Self::Tff | Self::Jkff | Self::SrLatch => "时序逻辑",
            _ => "组合逻辑",
        }
    }
    pub fn name(self) -> &'static str {
        match self {
            Self::Input => "开关",
            Self::Const0 => "常量 0",
            Self::Const1 => "常量 1",
            Self::Constant => "可编辑常量",
            Self::Clock => "时钟 1Hz",
            Self::Output => "LED",
            Self::Buffer => "BUF",
            Self::Not => "NOT",
            Self::And => "AND",
            Self::Nand => "NAND",
            Self::Or => "OR",
            Self::Nor => "NOR",
            Self::Xor => "XOR",
            Self::Xnor => "XNOR",
            Self::Equal => "相等比较",
            Self::Majority => "多数表决",
            Self::Mux2 => "MUX 2:1",
            Self::BitSelect => "位选择",
            Self::BusSlice => "总线切片",
            Self::BusConcat => "总线拼接",
            Self::Rom => "ROM",
            Self::Ram => "RAM",
            Self::Dff => "D 触发器",
            Self::Tff => "T 触发器",
            Self::Jkff => "JK 触发器",
            Self::SrLatch => "SR 锁存器",
        }
    }
    pub fn inputs(self) -> usize {
        match self {
            Self::Input | Self::Const0 | Self::Const1 | Self::Constant | Self::Clock => 0,
            Self::Output
            | Self::Buffer
            | Self::Not
            | Self::BitSelect
            | Self::BusSlice
            | Self::Rom => 1,
            Self::Ram => 4,
            Self::Majority | Self::Mux2 | Self::Jkff => 3,
            _ => 2,
        }
    }
    pub fn input_name(self, i: usize) -> &'static str {
        match self {
            Self::Mux2 => ["D0", "D1", "S"].get(i).copied().unwrap_or(""),
            Self::Dff => ["D", "CLK"].get(i).copied().unwrap_or(""),
            Self::Tff => ["T", "CLK"].get(i).copied().unwrap_or(""),
            Self::Jkff => ["J", "K", "CLK"].get(i).copied().unwrap_or(""),
            Self::SrLatch => ["S", "R"].get(i).copied().unwrap_or(""),
            Self::Majority => ["A", "B", "C"].get(i).copied().unwrap_or(""),
            Self::BitSelect | Self::BusSlice => "BUS",
            Self::BusConcat => ["LOW", "HIGH"].get(i).copied().unwrap_or(""),
            Self::Rom => "ADDR",
            Self::Ram => ["ADDR", "DIN", "WE", "CLK"].get(i).copied().unwrap_or(""),
            _ => ["A", "B"].get(i).copied().unwrap_or(""),
        }
    }
    pub fn is_sequential(self) -> bool {
        matches!(
            self,
            Self::Ram | Self::Dff | Self::Tff | Self::Jkff | Self::SrLatch
        )
    }
    pub fn lut_cost(self) -> usize {
        match self {
            Self::Input
            | Self::Const0
            | Self::Const1
            | Self::Constant
            | Self::Clock
            | Self::Output => 0,
            _ => 1,
        }
    }
}

#[derive(Clone, Serialize, Deserialize)]
pub struct Node {
    pub id: NodeId,
    pub kind: GateKind,
    pub pos: Pos2,
    #[serde(default)]
    pub label: String,
    #[serde(default = "default_width")]
    pub width: u16,
    #[serde(default)]
    pub delay_ps: u64,
    #[serde(default = "default_clock_period_ms")]
    pub clock_period_ms: u64,
    #[serde(default)]
    pub bit_index: u16,
    #[serde(default)]
    pub source_text: String,
    #[serde(default)]
    pub state_bus: LogicBus,
    #[serde(default = "default_address_width")]
    pub address_width: u8,
    #[serde(default)]
    pub memory: Vec<LogicBus>,
    pub value: bool,
    #[serde(default)]
    pub logic: Logic4,
    #[serde(default)]
    pub prev_clock_logic: Logic4,
    pub slot: Option<usize>,
}

#[derive(Clone, Copy, Serialize, Deserialize)]
pub struct Wire {
    pub from: NodeId,
    pub to: NodeId,
    pub input: usize,
}

#[derive(Clone, Serialize, Deserialize)]
pub struct Circuit {
    pub nodes: Vec<Node>,
    pub wires: Vec<Wire>,
    next_id: NodeId,
    pub slots: usize,
}

impl Default for Circuit {
    fn default() -> Self {
        Self {
            nodes: vec![],
            wires: vec![],
            next_id: 1,
            slots: 16,
        }
    }
}

impl Circuit {
    pub fn alu_example() -> Result<Self, String> {
        let mut circuit = Self::default();
        let a = circuit.add(GateKind::Constant, Pos2::new(60., 120.));
        let b = circuit.add(GateKind::Constant, Pos2::new(60., 300.));
        let op = circuit.add(GateKind::Input, Pos2::new(60., 470.));
        let and_gate = circuit.add(GateKind::And, Pos2::new(330., 150.));
        let xor_gate = circuit.add(GateKind::Xor, Pos2::new(330., 330.));
        let mux = circuit.add(GateKind::Mux2, Pos2::new(560., 240.));
        let result = circuit.add(GateKind::Output, Pos2::new(780., 240.));

        for (id, label, width, source) in [
            (a, "A", 4, Some("0xA")),
            (b, "B", 4, Some("0x6")),
            (op, "OP", 1, None),
            (and_gate, "A AND B", 4, None),
            (xor_gate, "A XOR B", 4, None),
            (mux, "ALU 选择", 4, None),
            (result, "RESULT", 4, None),
        ] {
            let node = circuit.nodes.iter_mut().find(|node| node.id == id).unwrap();
            node.label = label.into();
            node.width = width;
            node.state_bus = LogicBus::new(width as usize, Logic4::Zero);
            if let Some(source) = source {
                node.source_text = source.into();
            }
        }

        circuit.connect(a, and_gate, 0)?;
        circuit.connect(b, and_gate, 1)?;
        circuit.connect(a, xor_gate, 0)?;
        circuit.connect(b, xor_gate, 1)?;
        circuit.connect(and_gate, mux, 0)?;
        circuit.connect(xor_gate, mux, 1)?;
        circuit.connect(op, mux, 2)?;
        circuit.connect(mux, result, 0)?;
        circuit.allocate()?;
        circuit.evaluate();
        Ok(circuit)
    }

    pub fn add(&mut self, kind: GateKind, pos: Pos2) -> NodeId {
        let id = self.next_id;
        self.next_id += 1;
        self.nodes.push(Node {
            id,
            kind,
            pos,
            label: String::new(),
            width: 1,
            delay_ps: 0,
            clock_period_ms: 1_000,
            bit_index: 0,
            source_text: if kind == GateKind::Const1 {
                "1".into()
            } else {
                "0".into()
            },
            state_bus: LogicBus::new(1, Logic4::Zero),
            address_width: 4,
            memory: vec![],
            value: kind == GateKind::Const1,
            logic: Logic4::from_bool(kind == GateKind::Const1),
            prev_clock_logic: Logic4::Zero,
            slot: None,
        });
        id
    }
    pub fn remove(&mut self, id: NodeId) {
        self.nodes.retain(|n| n.id != id);
        self.wires.retain(|w| w.from != id && w.to != id);
    }
    pub fn extract_selection(&self, selection: &HashSet<NodeId>) -> Result<Self, String> {
        if selection.is_empty() {
            return Err("请先选择要创建模块的元件".into());
        }
        if selection
            .iter()
            .any(|id| !self.nodes.iter().any(|node| node.id == *id))
        {
            return Err("选区包含不存在的元件".into());
        }
        let originals: HashMap<_, _> = self
            .nodes
            .iter()
            .map(|node| (node.id, node.clone()))
            .collect();
        let mut result = self.clone();
        result.nodes.retain(|node| selection.contains(&node.id));
        result
            .wires
            .retain(|wire| selection.contains(&wire.from) && selection.contains(&wire.to));
        let incoming: Vec<_> = self
            .wires
            .iter()
            .filter(|wire| !selection.contains(&wire.from) && selection.contains(&wire.to))
            .copied()
            .collect();
        let outgoing: Vec<_> = self
            .wires
            .iter()
            .filter(|wire| selection.contains(&wire.from) && !selection.contains(&wire.to))
            .copied()
            .collect();
        let mut input_nodes = HashMap::new();
        for wire in incoming {
            let boundary = *input_nodes.entry(wire.from).or_insert_with(|| {
                let source = &originals[&wire.from];
                let id = result.next_id;
                result.next_id += 1;
                let mut node = source.clone();
                node.id = id;
                node.kind = GateKind::Input;
                node.pos = Pos2::new(
                    result
                        .nodes
                        .iter()
                        .map(|node| node.pos.x)
                        .fold(0.0_f32, f32::min)
                        - 150.,
                    source.pos.y,
                );
                node.label = if source.label.is_empty() {
                    format!("in_{}", source.id)
                } else {
                    format!("in_{}", source.label)
                };
                node.slot = None;
                result.nodes.push(node);
                id
            });
            result.wires.push(Wire {
                from: boundary,
                to: wire.to,
                input: wire.input,
            });
        }
        let mut output_nodes = HashMap::new();
        for wire in outgoing {
            output_nodes.entry(wire.from).or_insert_with(|| {
                let source = &originals[&wire.from];
                let id = result.next_id;
                result.next_id += 1;
                let mut node = source.clone();
                node.id = id;
                node.kind = GateKind::Output;
                node.pos = Pos2::new(
                    result
                        .nodes
                        .iter()
                        .map(|node| node.pos.x)
                        .fold(0.0_f32, f32::max)
                        + 150.,
                    source.pos.y,
                );
                node.label = if source.label.is_empty() {
                    format!("out_{}", source.id)
                } else {
                    format!("out_{}", source.label)
                };
                node.slot = None;
                result.nodes.push(node);
                result.wires.push(Wire {
                    from: wire.from,
                    to: id,
                    input: 0,
                });
                id
            });
        }
        Ok(result)
    }
    pub fn connect(&mut self, from: NodeId, to: NodeId, input: usize) -> Result<(), &'static str> {
        if from == to {
            return Err("不能连接到自身");
        }
        let source = self
            .nodes
            .iter()
            .find(|n| n.id == from)
            .ok_or("源元件不存在")?;
        let target = self.nodes.iter().find(|n| n.id == to).ok_or("目标不存在")?;
        if input >= target.kind.inputs() {
            return Err("输入端口不存在");
        }
        let control_port = (target.kind == GateKind::Mux2 && input == 2)
            || (matches!(target.kind, GateKind::Dff | GateKind::Tff | GateKind::Jkff)
                && input + 1 == target.kind.inputs())
            || (target.kind == GateKind::Ram && input >= 2);
        let memory_address = matches!(target.kind, GateKind::Rom | GateKind::Ram) && input == 0;
        let flexible = matches!(
            target.kind,
            GateKind::BitSelect | GateKind::BusSlice | GateKind::BusConcat
        );
        let expected = if control_port {
            1
        } else if memory_address {
            target.address_width.max(1) as u16
        } else {
            target.width.max(1)
        };
        if !flexible && source.width.max(1) != expected {
            return Err("端口位宽不匹配；地址、数据及1 bit控制端必须符合元件属性");
        }
        self.wires.retain(|w| !(w.to == to && w.input == input));
        self.wires.push(Wire { from, to, input });
        Ok(())
    }
    pub fn evaluate(&mut self) {
        if let Ok(values) = self.evaluate_logic4() {
            for n in &mut self.nodes {
                if let Some(logic) = values.get(&n.id).copied() {
                    n.logic = logic;
                    if let Some(value) = logic.as_bool() {
                        n.value = value
                    }
                }
            }
        }
    }
    pub fn evaluate_buses(&self) -> Result<HashMap<NodeId, LogicBus>, String> {
        let mut sim = Simulator::new();
        let mut nets = HashMap::new();
        for n in &self.nodes {
            nets.insert(n.id, sim.add_net(n.width.max(1) as usize));
        }
        let z = sim.add_net(1);
        for n in &self.nodes {
            let net = nets[&n.id];
            if matches!(
                n.kind,
                GateKind::Input
                    | GateKind::Const0
                    | GateKind::Const1
                    | GateKind::Constant
                    | GateKind::Clock
            ) || (n.kind.is_sequential() && n.kind != GateKind::Ram)
            {
                let source = match n.kind {
                    GateKind::Const0 => LogicBus::new(n.width.max(1) as usize, Logic4::Zero),
                    GateKind::Const1 => LogicBus::new(n.width.max(1) as usize, Logic4::One),
                    GateKind::Constant => LogicBus::parse(&n.source_text, n.width.max(1) as usize)
                        .unwrap_or_else(|_| LogicBus::new(n.width.max(1) as usize, Logic4::X)),
                    _ if n.kind.is_sequential() => {
                        Self::fit_bus(&n.state_bus, n.width.max(1) as usize, Logic4::Zero)
                    }
                    _ => LogicBus::new(n.width.max(1) as usize, Logic4::from_bool(n.value)),
                };
                sim.drive(net, n.id as usize + 10_000, source, 0);
                continue;
            }
            let op = match n.kind {
                GateKind::Output | GateKind::Buffer => GateOp::Buffer,
                GateKind::Not => GateOp::Not,
                GateKind::And => GateOp::And,
                GateKind::Nand => GateOp::Nand,
                GateKind::Or => GateOp::Or,
                GateKind::Nor => GateOp::Nor,
                GateKind::Xor => GateOp::Xor,
                GateKind::Xnor => GateOp::Xnor,
                GateKind::Equal => GateOp::Equal,
                GateKind::Majority => GateOp::Majority,
                GateKind::Mux2 => GateOp::Mux2,
                GateKind::BitSelect => GateOp::BitSelect(n.bit_index as usize),
                GateKind::BusSlice => GateOp::Slice(n.bit_index as usize),
                GateKind::BusConcat => GateOp::Concat2,
                GateKind::Rom | GateKind::Ram => GateOp::Rom(Self::memory_words(n)),
                _ => continue,
            };
            let inputs = (0..n.kind.inputs())
                .take(if n.kind == GateKind::Ram {
                    1
                } else {
                    n.kind.inputs()
                })
                .map(|i| {
                    self.wires
                        .iter()
                        .find(|w| w.to == n.id && w.input == i)
                        .and_then(|w| nets.get(&w.from))
                        .copied()
                        .unwrap_or(z)
                })
                .collect();
            sim.add_gate(op, inputs, net, n.delay_ps);
        }
        let settle_limit = self.nodes.iter().map(|n| n.delay_ps).sum::<u64>();
        sim.initialize();
        sim.run_until(settle_limit, 100_000)?;
        Ok(self
            .nodes
            .iter()
            .map(|n| (n.id, sim.value(nets[&n.id]).clone()))
            .collect())
    }
    pub fn evaluate_logic4(&self) -> Result<HashMap<NodeId, Logic4>, String> {
        Ok(self
            .evaluate_buses()?
            .into_iter()
            .map(|(id, bus)| (id, bus.bit(0)))
            .collect())
    }
    fn fit_bus(bus: &LogicBus, width: usize, fill: Logic4) -> LogicBus {
        let mut bits = bus.0.clone();
        bits.resize(width, fill);
        bits.truncate(width);
        LogicBus(bits)
    }
    fn memory_words(n: &Node) -> Vec<LogicBus> {
        let depth = 1usize << n.address_width.clamp(1, 16);
        (0..depth)
            .map(|i| {
                n.memory
                    .get(i)
                    .map(|w| Self::fit_bus(w, n.width.max(1) as usize, Logic4::Zero))
                    .unwrap_or_else(|| LogicBus::new(n.width.max(1) as usize, Logic4::Zero))
            })
            .collect()
    }
    fn known_address(bus: &LogicBus) -> Option<usize> {
        let mut address = 0usize;
        for (i, bit) in bus.0.iter().enumerate() {
            match bit {
                Logic4::One => address |= 1usize.checked_shl(i as u32)?,
                Logic4::Zero => {}
                _ => return None,
            }
        }
        Some(address)
    }
    pub fn tick_sequential(&mut self) {
        let Ok(values) = self.evaluate_buses() else {
            return;
        };
        let wires = self.wires.clone();
        let input = |id, i, width| {
            wires
                .iter()
                .find(|w| w.to == id && w.input == i)
                .and_then(|w| values.get(&w.from))
                .map(|b| Self::fit_bus(b, width, Logic4::X))
                .unwrap_or_else(|| LogicBus::new(width, Logic4::Z))
        };
        for n in &mut self.nodes {
            let width = n.width.max(1) as usize;
            match n.kind {
                GateKind::Dff | GateKind::Tff | GateKind::Jkff => {
                    let clk = input(n.id, n.kind.inputs() - 1, 1).bit(0);
                    let rising = n.prev_clock_logic == Logic4::Zero && clk == Logic4::One;
                    if rising {
                        let q = Self::fit_bus(&n.state_bus, width, Logic4::Zero);
                        n.state_bus = match n.kind {
                            GateKind::Dff => input(n.id, 0, width),
                            GateKind::Tff => q.map2(&input(n.id, 0, width), Logic4::xor),
                            GateKind::Jkff => {
                                let j = input(n.id, 0, width);
                                let k = input(n.id, 1, width);
                                LogicBus(
                                    (0..width)
                                        .map(|bit| match (j.bit(bit), k.bit(bit)) {
                                            (Logic4::Zero, Logic4::Zero) => q.bit(bit),
                                            (Logic4::Zero, Logic4::One) => Logic4::Zero,
                                            (Logic4::One, Logic4::Zero) => Logic4::One,
                                            (Logic4::One, Logic4::One) => q.bit(bit).not(),
                                            _ => Logic4::X,
                                        })
                                        .collect(),
                                )
                            }
                            _ => q,
                        };
                    }
                    n.prev_clock_logic = clk;
                }
                GateKind::SrLatch => {
                    let q = Self::fit_bus(&n.state_bus, width, Logic4::Zero);
                    let s = input(n.id, 0, width);
                    let r = input(n.id, 1, width);
                    n.state_bus = LogicBus(
                        (0..width)
                            .map(|bit| match (s.bit(bit), r.bit(bit)) {
                                (Logic4::Zero, Logic4::Zero) => q.bit(bit),
                                (Logic4::One, Logic4::Zero) => Logic4::One,
                                (Logic4::Zero, Logic4::One) => Logic4::Zero,
                                _ => Logic4::X,
                            })
                            .collect(),
                    );
                }
                GateKind::Ram => {
                    let clk = input(n.id, 3, 1).bit(0);
                    let rising = n.prev_clock_logic == Logic4::Zero && clk == Logic4::One;
                    if rising
                        && input(n.id, 2, 1).bit(0) == Logic4::One
                        && let Some(address) =
                            Self::known_address(&input(n.id, 0, n.address_width.max(1) as usize))
                    {
                        let depth = 1usize << n.address_width.clamp(1, 16);
                        if address < depth {
                            n.memory.resize(depth, LogicBus::new(width, Logic4::Zero));
                            n.memory[address] = input(n.id, 1, width);
                        }
                    }
                    n.prev_clock_logic = clk;
                }
                _ => {}
            }
            if n.kind.is_sequential() && n.kind != GateKind::Ram {
                n.logic = n.state_bus.bit(0);
                if let Some(v) = n.logic.as_bool() {
                    n.value = v
                }
            }
        }
    }
    pub fn allocate(&mut self) -> Result<(), String> {
        for n in &mut self.nodes {
            n.slot = None;
        }
        let mut occupied = HashSet::new();
        let needed = self.nodes.iter().filter(|n| n.kind.lut_cost() > 0).count();
        for n in self.nodes.iter_mut().filter(|n| n.kind.lut_cost() > 0) {
            let preferred = (n.id as usize * 7
                + self.wires.iter().filter(|w| w.to == n.id).count() * 3)
                % self.slots;
            let slot = (0..self.slots)
                .map(|d| (preferred + d) % self.slots)
                .find(|s| !occupied.contains(s))
                .ok_or_else(|| format!("LUT 不足：需要 {needed} 个，可用 {} 个", self.slots))?;
            occupied.insert(slot);
            n.slot = Some(slot);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn alu_example_selects_four_bit_and_or_xor_result() {
        let mut circuit = Circuit::alu_example().unwrap();
        let result = circuit
            .nodes
            .iter()
            .find(|node| node.label == "RESULT")
            .unwrap()
            .id;
        assert_eq!(
            circuit.evaluate_buses().unwrap()[&result].display_value(),
            "0x2"
        );
        circuit
            .nodes
            .iter_mut()
            .find(|node| node.label == "OP")
            .unwrap()
            .value = true;
        circuit.evaluate();
        assert_eq!(
            circuit.evaluate_buses().unwrap()[&result].display_value(),
            "0xC"
        );
    }

    #[test]
    fn and_gate_propagates_to_output() {
        let mut c = Circuit::default();
        let a = c.add(GateKind::Input, Pos2::ZERO);
        let b = c.add(GateKind::Input, Pos2::ZERO);
        let and = c.add(GateKind::And, Pos2::ZERO);
        let output = c.add(GateKind::Output, Pos2::ZERO);
        c.connect(a, and, 0).unwrap();
        c.connect(b, and, 1).unwrap();
        c.connect(and, output, 0).unwrap();
        c.nodes.iter_mut().find(|n| n.id == a).unwrap().value = true;
        c.nodes.iter_mut().find(|n| n.id == b).unwrap().value = true;
        c.evaluate();
        assert!(c.nodes.iter().find(|n| n.id == output).unwrap().value);
    }

    #[test]
    fn allocation_reports_capacity_exhaustion() {
        let mut c = Circuit {
            slots: 1,
            ..Default::default()
        };
        c.add(GateKind::And, Pos2::ZERO);
        c.add(GateKind::Xor, Pos2::ZERO);
        assert!(c.allocate().is_err());
    }

    #[test]
    fn mux_selects_requested_input() {
        let mut c = Circuit::default();
        let d0 = c.add(GateKind::Const0, Pos2::ZERO);
        let d1 = c.add(GateKind::Const1, Pos2::ZERO);
        let select = c.add(GateKind::Input, Pos2::ZERO);
        let mux = c.add(GateKind::Mux2, Pos2::ZERO);
        c.connect(d0, mux, 0).unwrap();
        c.connect(d1, mux, 1).unwrap();
        c.connect(select, mux, 2).unwrap();
        c.nodes.iter_mut().find(|n| n.id == select).unwrap().value = true;
        c.evaluate();
        assert!(c.nodes.iter().find(|n| n.id == mux).unwrap().value);
    }

    #[test]
    fn d_flip_flop_updates_only_on_rising_edge() {
        let mut c = Circuit::default();
        let data = c.add(GateKind::Input, Pos2::ZERO);
        let clock = c.add(GateKind::Input, Pos2::ZERO);
        let dff = c.add(GateKind::Dff, Pos2::ZERO);
        c.connect(data, dff, 0).unwrap();
        c.connect(clock, dff, 1).unwrap();
        c.nodes.iter_mut().find(|n| n.id == data).unwrap().value = true;
        c.tick_sequential();
        assert!(!c.nodes.iter().find(|n| n.id == dff).unwrap().value);
        c.nodes.iter_mut().find(|n| n.id == clock).unwrap().value = true;
        c.tick_sequential();
        assert!(c.nodes.iter().find(|n| n.id == dff).unwrap().value);
        c.nodes.iter_mut().find(|n| n.id == data).unwrap().value = false;
        c.tick_sequential();
        assert!(c.nodes.iter().find(|n| n.id == dff).unwrap().value);
    }

    #[test]
    fn unconnected_input_propagates_high_impedance_and_unknown() {
        let mut c = Circuit::default();
        let buffer = c.add(GateKind::Buffer, Pos2::ZERO);
        let not = c.add(GateKind::Not, Pos2::ZERO);
        c.connect(buffer, not, 0).unwrap();
        c.evaluate();
        assert_eq!(
            c.nodes.iter().find(|n| n.id == buffer).unwrap().logic,
            Logic4::Z
        );
        assert_eq!(
            c.nodes.iter().find(|n| n.id == not).unwrap().logic,
            Logic4::X
        );
    }

    #[test]
    fn bus_width_and_gate_delay_reach_event_engine() {
        let mut c = Circuit::default();
        let one = c.add(GateKind::Const1, Pos2::ZERO);
        let inv = c.add(GateKind::Not, Pos2::ZERO);
        c.nodes.iter_mut().find(|n| n.id == one).unwrap().width = 8;
        let node = c.nodes.iter_mut().find(|n| n.id == inv).unwrap();
        node.width = 8;
        node.delay_ps = 250;
        c.connect(one, inv, 0).unwrap();
        let buses = c.evaluate_buses().unwrap();
        assert_eq!(buses[&inv], LogicBus::new(8, Logic4::Zero));
    }

    #[test]
    fn connection_rejects_bus_width_mismatch() {
        let mut c = Circuit::default();
        let a = c.add(GateKind::Input, Pos2::ZERO);
        let gate = c.add(GateKind::And, Pos2::ZERO);
        c.nodes.iter_mut().find(|n| n.id == a).unwrap().width = 8;
        assert!(c.connect(a, gate, 0).is_err());
        c.nodes.iter_mut().find(|n| n.id == gate).unwrap().width = 8;
        assert!(c.connect(a, gate, 0).is_ok());
    }

    #[test]
    fn concat_slice_and_bit_select_transform_buses() {
        let mut c = Circuit::default();
        let low = c.add(GateKind::Const1, Pos2::ZERO);
        let high = c.add(GateKind::Const0, Pos2::ZERO);
        let concat = c.add(GateKind::BusConcat, Pos2::ZERO);
        let slice = c.add(GateKind::BusSlice, Pos2::ZERO);
        let select = c.add(GateKind::BitSelect, Pos2::ZERO);
        for id in [low, high] {
            c.nodes.iter_mut().find(|n| n.id == id).unwrap().width = 2;
        }
        c.nodes.iter_mut().find(|n| n.id == concat).unwrap().width = 4;
        let slice_node = c.nodes.iter_mut().find(|n| n.id == slice).unwrap();
        slice_node.width = 2;
        slice_node.bit_index = 1;
        c.nodes
            .iter_mut()
            .find(|n| n.id == select)
            .unwrap()
            .bit_index = 1;
        c.connect(low, concat, 0).unwrap();
        c.connect(high, concat, 1).unwrap();
        c.connect(concat, slice, 0).unwrap();
        c.connect(concat, select, 0).unwrap();
        let buses = c.evaluate_buses().unwrap();
        assert_eq!(buses[&concat].display_value(), "0x3");
        assert_eq!(buses[&slice].0, vec![Logic4::One, Logic4::Zero]);
        assert_eq!(buses[&select], LogicBus::new(1, Logic4::One));
    }

    #[test]
    fn editable_constant_drives_multibit_four_state_logic() {
        let mut c = Circuit::default();
        let constant = c.add(GateKind::Constant, Pos2::ZERO);
        let inv = c.add(GateKind::Not, Pos2::ZERO);
        for id in [constant, inv] {
            c.nodes.iter_mut().find(|n| n.id == id).unwrap().width = 8;
        }
        c.nodes
            .iter_mut()
            .find(|n| n.id == constant)
            .unwrap()
            .source_text = "0xA5".into();
        c.connect(constant, inv, 0).unwrap();
        let buses = c.evaluate_buses().unwrap();
        assert_eq!(buses[&constant].display_value(), "0xA5");
        assert_eq!(buses[&inv].display_value(), "0x5A");
        c.nodes
            .iter_mut()
            .find(|n| n.id == constant)
            .unwrap()
            .source_text = "0b10xz".into();
        let buses = c.evaluate_buses().unwrap();
        assert_eq!(buses[&constant].vcd_bits(), "000010xz");
        c.nodes
            .iter_mut()
            .find(|n| n.id == constant)
            .unwrap()
            .source_text = "0x1FF".into();
        let buses = c.evaluate_buses().unwrap();
        assert_eq!(buses[&constant], LogicBus::new(8, Logic4::X));
    }

    #[test]
    fn multibit_dff_captures_complete_bus_on_rising_edge() {
        let mut c = Circuit::default();
        let data = c.add(GateKind::Constant, Pos2::ZERO);
        let clk = c.add(GateKind::Input, Pos2::ZERO);
        let dff = c.add(GateKind::Dff, Pos2::ZERO);
        c.nodes.iter_mut().find(|n| n.id == data).unwrap().width = 8;
        c.nodes
            .iter_mut()
            .find(|n| n.id == data)
            .unwrap()
            .source_text = "0xA5".into();
        c.nodes.iter_mut().find(|n| n.id == dff).unwrap().width = 8;
        c.connect(data, dff, 0).unwrap();
        c.connect(clk, dff, 1).unwrap();
        c.tick_sequential();
        c.nodes.iter_mut().find(|n| n.id == clk).unwrap().value = true;
        c.tick_sequential();
        assert_eq!(c.evaluate_buses().unwrap()[&dff].display_value(), "0xA5");
    }

    #[test]
    fn multibit_tff_toggles_each_enabled_bit() {
        let mut c = Circuit::default();
        let mask = c.add(GateKind::Constant, Pos2::ZERO);
        let clk = c.add(GateKind::Input, Pos2::ZERO);
        let tff = c.add(GateKind::Tff, Pos2::ZERO);
        c.nodes.iter_mut().find(|n| n.id == mask).unwrap().width = 8;
        c.nodes
            .iter_mut()
            .find(|n| n.id == mask)
            .unwrap()
            .source_text = "0x0F".into();
        c.nodes.iter_mut().find(|n| n.id == tff).unwrap().width = 8;
        c.connect(mask, tff, 0).unwrap();
        c.connect(clk, tff, 1).unwrap();
        c.tick_sequential();
        c.nodes.iter_mut().find(|n| n.id == clk).unwrap().value = true;
        c.tick_sequential();
        assert_eq!(c.evaluate_buses().unwrap()[&tff].display_value(), "0x0F");
    }

    #[test]
    fn sr_invalid_state_becomes_unknown_per_bit() {
        let mut c = Circuit::default();
        let set = c.add(GateKind::Const1, Pos2::ZERO);
        let reset = c.add(GateKind::Const1, Pos2::ZERO);
        let sr = c.add(GateKind::SrLatch, Pos2::ZERO);
        for id in [set, reset, sr] {
            c.nodes.iter_mut().find(|n| n.id == id).unwrap().width = 4;
        }
        c.connect(set, sr, 0).unwrap();
        c.connect(reset, sr, 1).unwrap();
        c.tick_sequential();
        assert_eq!(
            c.evaluate_buses().unwrap()[&sr],
            LogicBus::new(4, Logic4::X)
        );
    }

    #[test]
    fn rom_reads_words_and_unknown_address_returns_x() {
        let mut c = Circuit::default();
        let address = c.add(GateKind::Constant, Pos2::ZERO);
        let rom = c.add(GateKind::Rom, Pos2::ZERO);
        let a = c.nodes.iter_mut().find(|n| n.id == address).unwrap();
        a.width = 2;
        a.source_text = "1".into();
        let r = c.nodes.iter_mut().find(|n| n.id == rom).unwrap();
        r.width = 8;
        r.address_width = 2;
        r.memory = vec![
            LogicBus::parse("0x12", 8).unwrap(),
            LogicBus::parse("0x34", 8).unwrap(),
        ];
        c.connect(address, rom, 0).unwrap();
        assert_eq!(c.evaluate_buses().unwrap()[&rom].display_value(), "0x34");
        c.nodes
            .iter_mut()
            .find(|n| n.id == address)
            .unwrap()
            .source_text = "0b0x".into();
        assert_eq!(
            c.evaluate_buses().unwrap()[&rom],
            LogicBus::new(8, Logic4::X)
        );
    }

    #[test]
    fn ram_writes_on_rising_edge_and_reads_asynchronously() {
        let mut c = Circuit::default();
        let address = c.add(GateKind::Constant, Pos2::ZERO);
        let data = c.add(GateKind::Constant, Pos2::ZERO);
        let we = c.add(GateKind::Const1, Pos2::ZERO);
        let clk = c.add(GateKind::Input, Pos2::ZERO);
        let ram = c.add(GateKind::Ram, Pos2::ZERO);
        let a = c.nodes.iter_mut().find(|n| n.id == address).unwrap();
        a.width = 2;
        a.source_text = "1".into();
        let d = c.nodes.iter_mut().find(|n| n.id == data).unwrap();
        d.width = 8;
        d.source_text = "0xA5".into();
        let m = c.nodes.iter_mut().find(|n| n.id == ram).unwrap();
        m.width = 8;
        m.address_width = 2;
        c.connect(address, ram, 0).unwrap();
        c.connect(data, ram, 1).unwrap();
        c.connect(we, ram, 2).unwrap();
        c.connect(clk, ram, 3).unwrap();
        assert_eq!(c.evaluate_buses().unwrap()[&ram].display_value(), "0x00");
        c.tick_sequential();
        c.nodes.iter_mut().find(|n| n.id == clk).unwrap().value = true;
        c.tick_sequential();
        assert_eq!(c.evaluate_buses().unwrap()[&ram].display_value(), "0xA5");
    }
}
