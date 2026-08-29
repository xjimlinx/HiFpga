use crate::logic::{Logic4, LogicBus};
use crate::netlist::{CellRef, Direction, HierarchicalNetlist, Instance, Module};
use crate::simulator::{GateOp, NetId, Simulator};
use serde_json::{Map, Value};
use std::collections::{BTreeMap, HashMap};
use std::fmt::Write as _;
use std::path::Path;

#[derive(Debug, PartialEq, Eq)]
pub struct HierarchicalResult {
    pub outputs: HashMap<String, LogicBus>,
    pub processed_events: usize,
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct WavePoint {
    pub time_ps: u64,
    pub value: LogicBus,
}

pub struct HierarchicalSession {
    simulator: Simulator,
    inputs: Vec<(String, u16, NetId, usize)>,
    outputs: Vec<(String, NetId)>,
    clocks: Vec<ClockSchedule>,
    probes: Vec<(String, NetId)>,
    history: HashMap<String, Vec<WavePoint>>,
}

struct ClockSchedule {
    net: NetId,
    driver: usize,
    half_period: u64,
    next_time: u64,
    next_value: Logic4,
}

impl HierarchicalSession {
    pub fn time(&self) -> u64 {
        self.simulator.time()
    }
    pub fn waveforms(&self) -> &HashMap<String, Vec<WavePoint>> {
        &self.history
    }
    pub fn export_vcd(&self, path: &Path) -> Result<(), String> {
        write_hierarchy_vcd(path, &self.history)
    }
    pub fn advance_to(
        &mut self,
        limit_ps: u64,
        values: &HashMap<String, LogicBus>,
        max_events: usize,
    ) -> Result<HierarchicalResult, String> {
        if limit_ps < self.time() {
            return Err(format!(
                "会话当前位于 {}ps；如需回退请重置会话",
                self.time()
            ));
        }
        let drive_time = self.time();
        for (name, width, net, driver) in &self.inputs {
            let value = values
                .get(name)
                .cloned()
                .unwrap_or_else(|| LogicBus::new(*width as usize, Logic4::Z));
            if value.width() != *width as usize {
                return Err(format!(
                    "顶层输入 {name} 需要 {width} bit，实际为 {} bit",
                    value.width()
                ));
            }
            self.simulator.drive(*net, *driver, value, drive_time);
        }
        for clock in &mut self.clocks {
            while clock.next_time <= limit_ps {
                self.simulator.drive(
                    clock.net,
                    clock.driver,
                    LogicBus::new(1, clock.next_value),
                    clock.next_time,
                );
                clock.next_time = clock.next_time.saturating_add(clock.half_period);
                clock.next_value = if clock.next_value == Logic4::Zero {
                    Logic4::One
                } else {
                    Logic4::Zero
                };
                if clock.next_time == u64::MAX {
                    break;
                }
            }
        }
        for (name, net) in &self.probes {
            self.history.entry(name.clone()).or_insert_with(|| {
                vec![WavePoint {
                    time_ps: drive_time,
                    value: self.simulator.value(*net).clone(),
                }]
            });
        }
        let watched: Vec<_> = self.probes.iter().map(|(_, net)| *net).collect();
        let (processed_events, changes) = self
            .simulator
            .run_until_traced(limit_ps, max_events, &watched)?;
        for change in changes {
            for (name, _) in self.probes.iter().filter(|(_, net)| *net == change.net) {
                let points = self.history.entry(name.clone()).or_default();
                let point = WavePoint {
                    time_ps: change.time,
                    value: change.value.clone(),
                };
                if points
                    .last()
                    .is_some_and(|last| last.time_ps == point.time_ps)
                {
                    *points.last_mut().unwrap() = point
                } else if points.last().is_none_or(|last| last.value != point.value) {
                    points.push(point)
                }
            }
        }
        let outputs = self
            .outputs
            .iter()
            .map(|(name, net)| (name.clone(), self.simulator.value(*net).clone()))
            .collect();
        Ok(HierarchicalResult {
            outputs,
            processed_events,
        })
    }
}

#[derive(Default)]
struct VcdScope {
    children: BTreeMap<String, VcdScope>,
    signals: Vec<(usize, String)>,
}
fn vcd_id(mut index: usize) -> String {
    let mut id = String::new();
    loop {
        id.push((b'!' + (index % 94) as u8) as char);
        index /= 94;
        if index == 0 {
            break;
        }
    }
    id
}
fn vcd_name(text: &str) -> String {
    let mut result = String::new();
    for (index, ch) in text.chars().enumerate() {
        if (ch == '_' || ch.is_ascii_alphanumeric()) && !(index == 0 && ch.is_ascii_digit()) {
            result.push(ch)
        } else {
            result.push('_')
        }
    }
    if result.is_empty() {
        "unnamed".into()
    } else {
        result
    }
}
fn write_vcd_value(out: &mut String, value: &LogicBus, id: &str) {
    if value.width() == 1 {
        writeln!(out, "{}{}", value.vcd_bits(), id).unwrap()
    } else {
        writeln!(out, "b{} {}", value.vcd_bits(), id).unwrap()
    }
}
fn write_scope_definitions(
    out: &mut String,
    scope: &VcdScope,
    name: &str,
    signals: &[(String, Vec<WavePoint>)],
) {
    writeln!(out, "$scope module {} $end", vcd_name(name)).unwrap();
    for (index, leaf) in &scope.signals {
        let width = signals[*index]
            .1
            .first()
            .map(|point| point.value.width())
            .unwrap_or(1)
            .max(1);
        writeln!(
            out,
            "$var wire {width} {} {}_{} $end",
            vcd_id(*index),
            vcd_name(leaf),
            index
        )
        .unwrap();
    }
    for (child_index, (child_name, child)) in scope.children.iter().enumerate() {
        write_scope_definitions(
            out,
            child,
            &format!("{}_{}", vcd_name(child_name), child_index),
            signals,
        )
    }
    out.push_str("$upscope $end\n");
}
fn write_hierarchy_vcd(
    path: &Path,
    history: &HashMap<String, Vec<WavePoint>>,
) -> Result<(), String> {
    if history.is_empty() {
        return Err("层次会话尚无波形；请先推进仿真".into());
    }
    let mut signals: Vec<_> = history
        .iter()
        .map(|(name, points)| (name.clone(), points.clone()))
        .collect();
    signals.sort_by(|a, b| a.0.cmp(&b.0));
    let mut root = VcdScope::default();
    for (index, (path, _)) in signals.iter().enumerate() {
        let parts: Vec<_> = path.split('.').collect();
        let Some((leaf, scopes)) = parts.split_last() else {
            continue;
        };
        let mut scope = &mut root;
        for component in scopes {
            scope = scope.children.entry((*component).to_owned()).or_default()
        }
        scope.signals.push((index, (*leaf).to_owned()));
    }
    let mut out = String::from("$date\n  generated by HiFPGA hierarchical simulator\n$end\n");
    writeln!(out, "$version HiFPGA {} $end", env!("CARGO_PKG_VERSION")).unwrap();
    out.push_str("$timescale 1ps $end\n");
    for (index, (name, child)) in root.children.iter().enumerate() {
        write_scope_definitions(
            &mut out,
            child,
            &format!("{}_{}", vcd_name(name), index),
            &signals,
        )
    }
    for (index, leaf) in &root.signals {
        let width = signals[*index]
            .1
            .first()
            .map(|point| point.value.width())
            .unwrap_or(1)
            .max(1);
        writeln!(
            out,
            "$var wire {width} {} {}_{} $end",
            vcd_id(*index),
            vcd_name(leaf),
            index
        )
        .unwrap();
    }
    out.push_str("$enddefinitions $end\n$dumpvars\n");
    for (index, (_, points)) in signals.iter().enumerate() {
        let width = points.first().map(|point| point.value.width()).unwrap_or(1);
        let initial = points
            .iter()
            .rev()
            .find(|point| point.time_ps == 0)
            .or_else(|| points.first())
            .map(|point| point.value.clone())
            .unwrap_or_else(|| LogicBus::new(width, Logic4::Z));
        write_vcd_value(&mut out, &initial, &vcd_id(index));
    }
    out.push_str("$end\n");
    let mut timeline: BTreeMap<u64, Vec<(usize, LogicBus)>> = BTreeMap::new();
    for (index, (_, points)) in signals.iter().enumerate() {
        for point in points.iter().filter(|point| point.time_ps > 0) {
            timeline
                .entry(point.time_ps)
                .or_default()
                .push((index, point.value.clone()));
        }
    }
    for (time, changes) in timeline {
        writeln!(out, "#{time}").unwrap();
        for (index, value) in changes {
            write_vcd_value(&mut out, &value, &vcd_id(index));
        }
    }
    std::fs::write(path, out).map_err(|error| format!("层次 VCD 写入失败：{error}"))
}

struct Elaborator<'a> {
    document: &'a HierarchicalNetlist,
    simulator: Simulator,
    next_driver: usize,
    clocks: Vec<ClockSchedule>,
    probes: Vec<(String, NetId)>,
}

impl<'a> Elaborator<'a> {
    fn new(document: &'a HierarchicalNetlist) -> Self {
        Self {
            document,
            simulator: Simulator::new(),
            next_driver: 1_000_000,
            clocks: Vec::new(),
            probes: Vec::new(),
        }
    }

    fn module(&self, name: &str) -> Result<&'a Module, String> {
        self.document
            .modules
            .iter()
            .find(|module| module.name == name)
            .ok_or_else(|| format!("模块 {name} 不存在"))
    }

    fn drive(&mut self, net: NetId, value: LogicBus) {
        let driver = self.next_driver;
        self.next_driver += 1;
        self.simulator.drive(net, driver, value, 0);
    }

    fn elaborate(
        &mut self,
        module_name: &str,
        path: &str,
        bindings: &HashMap<String, NetId>,
    ) -> Result<HashMap<String, NetId>, String> {
        let module = self.module(module_name)?.clone();
        let mut nets = HashMap::new();
        for net in &module.nets {
            let id = bindings
                .get(&net.name)
                .copied()
                .unwrap_or_else(|| self.simulator.add_net(net.width.max(1) as usize));
            nets.insert(net.name.clone(), id);
            self.probes.push((format!("{path}.{}", net.name), id));
        }
        for instance in &module.instances {
            match &instance.cell {
                CellRef::Primitive { name, parameters } => {
                    self.add_primitive(instance, name, parameters, &nets, path)?
                }
                CellRef::Module { name } => {
                    let child = self.module(name)?.clone();
                    let mut child_bindings = HashMap::new();
                    for port in &child.ports {
                        let connection = instance
                            .connections
                            .iter()
                            .find(|connection| connection.pin == port.name)
                            .ok_or_else(|| {
                                format!("{path}/{} 缺少端口 {}", instance.name, port.name)
                            })?;
                        child_bindings.insert(port.net.clone(), nets[&connection.net]);
                    }
                    self.elaborate(name, &format!("{path}/{}", instance.name), &child_bindings)?;
                }
            }
        }
        Ok(nets)
    }

    fn add_primitive(
        &mut self,
        instance: &Instance,
        name: &str,
        parameters: &Map<String, Value>,
        nets: &HashMap<String, NetId>,
        path: &str,
    ) -> Result<(), String> {
        let output = instance
            .connections
            .iter()
            .find(|connection| connection.pin == "Y" && connection.direction != Direction::Input)
            .ok_or_else(|| format!("{path}/{} 的基础元件 {name} 缺少输出 Y", instance.name))?;
        let output_net = nets[&output.net];
        let width = output.width.max(1) as usize;
        match name {
            "Const0" => {
                self.drive(output_net, LogicBus::new(width, Logic4::Zero));
                return Ok(());
            }
            "Const1" => {
                self.drive(output_net, LogicBus::new(width, Logic4::One));
                return Ok(());
            }
            "Constant" => {
                let text = parameters
                    .get("value")
                    .and_then(Value::as_str)
                    .ok_or_else(|| format!("{path}/{} 缺少常量 value 参数", instance.name))?;
                self.drive(
                    output_net,
                    LogicBus::parse(text, width)
                        .map_err(|error| format!("{path}/{}：{error}", instance.name))?,
                );
                return Ok(());
            }
            "Clock" => {
                let period_ps = parameters
                    .get("period_ps")
                    .and_then(Value::as_u64)
                    .or_else(|| {
                        parameters
                            .get("period_ms")
                            .and_then(Value::as_u64)
                            .and_then(|ms| ms.checked_mul(1_000_000_000))
                    })
                    .unwrap_or(1_000_000_000_000)
                    .max(2);
                let driver = self.next_driver;
                self.next_driver += 1;
                self.clocks.push(ClockSchedule {
                    net: output_net,
                    driver,
                    half_period: period_ps / 2,
                    next_time: 0,
                    next_value: Logic4::Zero,
                });
                return Ok(());
            }
            _ => {}
        }
        let (op, pins): (GateOp, &[&str]) = match name {
            "Buffer" => (GateOp::Buffer, &["A"]),
            "Not" => (GateOp::Not, &["A"]),
            "And" => (GateOp::And, &["A", "B"]),
            "Nand" => (GateOp::Nand, &["A", "B"]),
            "Or" => (GateOp::Or, &["A", "B"]),
            "Nor" => (GateOp::Nor, &["A", "B"]),
            "Xor" => (GateOp::Xor, &["A", "B"]),
            "Xnor" => (GateOp::Xnor, &["A", "B"]),
            "Equal" => (GateOp::Equal, &["A", "B"]),
            "Majority" => (GateOp::Majority, &["A", "B", "C"]),
            "Mux2" => (GateOp::Mux2, &["D0", "D1", "S"]),
            "BitSelect" => (
                GateOp::BitSelect(parameter_usize(parameters, "bit_index", 0)),
                &["BUS"],
            ),
            "BusSlice" => (
                GateOp::Slice(parameter_usize(parameters, "bit_index", 0)),
                &["BUS"],
            ),
            "BusConcat" => (GateOp::Concat2, &["LOW", "HIGH"]),
            "Rom" => (
                GateOp::Rom(memory_words(parameters, width, path, &instance.name)?),
                &["ADDR"],
            ),
            "Dff" => (
                GateOp::Dff {
                    initial: initial_state(parameters, width, path, &instance.name)?,
                    initial_clock: initial_clock(parameters),
                },
                &["D", "CLK"],
            ),
            "Tff" => (
                GateOp::Tff {
                    initial: initial_state(parameters, width, path, &instance.name)?,
                    initial_clock: initial_clock(parameters),
                },
                &["T", "CLK"],
            ),
            "Jkff" => (
                GateOp::Jkff {
                    initial: initial_state(parameters, width, path, &instance.name)?,
                    initial_clock: initial_clock(parameters),
                },
                &["J", "K", "CLK"],
            ),
            "SrLatch" => (
                GateOp::SrLatch {
                    initial: initial_state(parameters, width, path, &instance.name)?,
                },
                &["S", "R"],
            ),
            "Ram" => (
                GateOp::Ram {
                    initial: memory_words(parameters, width, path, &instance.name)?,
                    initial_clock: initial_clock(parameters),
                },
                &["ADDR", "DIN", "WE", "CLK"],
            ),
            _ => return Err(format!("{path}/{}：未知基础元件 {name}", instance.name)),
        };
        let mut input_nets = Vec::new();
        for pin in pins {
            if let Some(connection) = instance
                .connections
                .iter()
                .find(|connection| connection.pin == *pin)
            {
                input_nets.push(nets[&connection.net]);
            } else {
                input_nets.push(
                    self.simulator
                        .add_net(if matches!(*pin, "S" | "WE" | "CLK") {
                            1
                        } else {
                            width
                        }),
                );
            }
        }
        let delay = parameters
            .get("delay_ps")
            .and_then(Value::as_u64)
            .unwrap_or(0);
        self.simulator.add_gate(op, input_nets, output_net, delay);
        Ok(())
    }
}

fn parameter_usize(parameters: &Map<String, Value>, name: &str, fallback: usize) -> usize {
    parameters
        .get(name)
        .and_then(Value::as_u64)
        .map(|value| value as usize)
        .unwrap_or(fallback)
}
fn initial_state(
    parameters: &Map<String, Value>,
    width: usize,
    path: &str,
    instance: &str,
) -> Result<LogicBus, String> {
    parameters
        .get("state")
        .and_then(Value::as_str)
        .map(|bits| LogicBus::parse(&format!("0b{bits}"), width))
        .transpose()
        .map_err(|error| format!("{path}/{instance} 的初始状态：{error}"))
        .map(|state| state.unwrap_or_else(|| LogicBus::new(width, Logic4::Zero)))
}
fn initial_clock(parameters: &Map<String, Value>) -> Logic4 {
    match parameters
        .get("previous_clock")
        .and_then(Value::as_str)
        .unwrap_or("0")
    {
        "0" => Logic4::Zero,
        "1" => Logic4::One,
        "X" | "x" => Logic4::X,
        _ => Logic4::Z,
    }
}

fn memory_words(
    parameters: &Map<String, Value>,
    width: usize,
    path: &str,
    instance: &str,
) -> Result<Vec<LogicBus>, String> {
    let mut result: Vec<LogicBus> = parameters
        .get("memory")
        .and_then(Value::as_array)
        .map(|words| {
            words
                .iter()
                .enumerate()
                .map(|(address, word)| {
                    let bits = word.as_str().ok_or_else(|| {
                        format!("{path}/{instance} 的 memory[{address}] 不是字符串")
                    })?;
                    LogicBus::parse(&format!("0b{bits}"), width)
                        .map_err(|error| format!("{path}/{instance} 的 memory[{address}]：{error}"))
                })
                .collect()
        })
        .unwrap_or_else(|| Ok(Vec::new()))?;
    if let Some(address_width) = parameters.get("address_width").and_then(Value::as_u64) {
        result.resize(
            1usize << address_width.clamp(1, 16),
            LogicBus::new(width, Logic4::Zero),
        );
    }
    Ok(result)
}

impl HierarchicalNetlist {
    pub fn compile_session(&self) -> Result<HierarchicalSession, String> {
        self.validate()?;
        let mut elaborator = Elaborator::new(self);
        let top = elaborator.module(&self.top)?.clone();
        let nets = elaborator.elaborate(&self.top, &self.top, &HashMap::new())?;
        let mut inputs = Vec::new();
        for port in top
            .ports
            .iter()
            .filter(|port| matches!(port.direction, Direction::Input | Direction::Inout))
        {
            let driver = elaborator.next_driver;
            elaborator.next_driver += 1;
            inputs.push((port.name.clone(), port.width, nets[&port.net], driver));
        }
        let outputs = top
            .ports
            .iter()
            .filter(|port| matches!(port.direction, Direction::Output | Direction::Inout))
            .map(|port| (port.name.clone(), nets[&port.net]))
            .collect();
        elaborator.simulator.initialize();
        Ok(HierarchicalSession {
            simulator: elaborator.simulator,
            inputs,
            outputs,
            clocks: elaborator.clocks,
            probes: elaborator.probes,
            history: HashMap::new(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::netlist::{
        CellRef, Direction, FORMAT, HierarchicalNetlist, Instance, Module, Net, PinConnection,
        Port, VERSION,
    };
    use serde_json::json;

    fn pin(pin: &str, direction: Direction, net: &str) -> PinConnection {
        PinConnection {
            pin: pin.into(),
            direction,
            width: 1,
            net: net.into(),
        }
    }
    fn simulate(
        document: &HierarchicalNetlist,
        inputs: &HashMap<String, LogicBus>,
        limit: u64,
    ) -> HierarchicalResult {
        document
            .compile_session()
            .unwrap()
            .advance_to(limit, inputs, 100)
            .unwrap()
    }
    fn gate(name: &str, cell: &str, a: &str, b: &str, y: &str, delay: u64) -> Instance {
        Instance {
            name: name.into(),
            cell: CellRef::Primitive {
                name: cell.into(),
                parameters: serde_json::from_value(json!({"delay_ps":delay,"width":1})).unwrap(),
            },
            connections: vec![
                pin("A", Direction::Input, a),
                pin("B", Direction::Input, b),
                pin("Y", Direction::Output, y),
            ],
        }
    }

    fn half_adder_document() -> HierarchicalNetlist {
        let half = Module {
            name: "half_adder".into(),
            ports: vec![
                Port {
                    name: "A".into(),
                    direction: Direction::Input,
                    width: 1,
                    net: "a".into(),
                },
                Port {
                    name: "B".into(),
                    direction: Direction::Input,
                    width: 1,
                    net: "b".into(),
                },
                Port {
                    name: "SUM".into(),
                    direction: Direction::Output,
                    width: 1,
                    net: "sum".into(),
                },
                Port {
                    name: "CARRY".into(),
                    direction: Direction::Output,
                    width: 1,
                    net: "carry".into(),
                },
            ],
            nets: ["a", "b", "sum", "carry"]
                .map(|name| Net {
                    name: name.into(),
                    width: 1,
                })
                .into(),
            instances: vec![
                gate("sum_gate", "Xor", "a", "b", "sum", 5),
                gate("carry_gate", "And", "a", "b", "carry", 7),
            ],
        };
        let top = Module {
            name: "top".into(),
            ports: vec![
                Port {
                    name: "A".into(),
                    direction: Direction::Input,
                    width: 1,
                    net: "a".into(),
                },
                Port {
                    name: "B".into(),
                    direction: Direction::Input,
                    width: 1,
                    net: "b".into(),
                },
                Port {
                    name: "SUM".into(),
                    direction: Direction::Output,
                    width: 1,
                    net: "sum".into(),
                },
                Port {
                    name: "CARRY".into(),
                    direction: Direction::Output,
                    width: 1,
                    net: "carry".into(),
                },
            ],
            nets: ["a", "b", "sum", "carry"]
                .map(|name| Net {
                    name: name.into(),
                    width: 1,
                })
                .into(),
            instances: vec![Instance {
                name: "u_half".into(),
                cell: CellRef::Module {
                    name: "half_adder".into(),
                },
                connections: vec![
                    pin("A", Direction::Input, "a"),
                    pin("B", Direction::Input, "b"),
                    pin("SUM", Direction::Output, "sum"),
                    pin("CARRY", Direction::Output, "carry"),
                ],
            }],
        };
        HierarchicalNetlist {
            format: FORMAT.into(),
            version: VERSION,
            top: "top".into(),
            modules: vec![top, half],
        }
    }

    #[test]
    fn hierarchical_multi_output_module_runs_through_event_queue() {
        let document = half_adder_document();
        let inputs = HashMap::from([
            ("A".into(), LogicBus::new(1, Logic4::One)),
            ("B".into(), LogicBus::new(1, Logic4::One)),
        ]);
        let before = simulate(&document, &inputs, 4);
        assert_eq!(before.outputs["SUM"].bit(0), Logic4::Z);
        let result = simulate(&document, &inputs, 7);
        assert_eq!(result.outputs["SUM"].bit(0), Logic4::Zero);
        assert_eq!(result.outputs["CARRY"].bit(0), Logic4::One);
        assert!(result.processed_events > 0);
    }

    #[test]
    fn unknown_input_propagates_across_module_boundary() {
        let document = half_adder_document();
        let inputs = HashMap::from([
            ("A".into(), LogicBus::new(1, Logic4::X)),
            ("B".into(), LogicBus::new(1, Logic4::One)),
        ]);
        let result = simulate(&document, &inputs, 10);
        assert_eq!(result.outputs["SUM"].bit(0), Logic4::X);
        assert_eq!(result.outputs["CARRY"].bit(0), Logic4::X);
    }

    #[test]
    fn reusable_module_preserves_bus_width_across_two_instances() {
        let bus_pin = |pin: &str, direction: Direction, net: &str| PinConnection {
            pin: pin.into(),
            direction,
            width: 8,
            net: net.into(),
        };
        let inverter = Module {
            name: "inv8".into(),
            ports: vec![
                Port {
                    name: "A".into(),
                    direction: Direction::Input,
                    width: 8,
                    net: "a".into(),
                },
                Port {
                    name: "Y".into(),
                    direction: Direction::Output,
                    width: 8,
                    net: "y".into(),
                },
            ],
            nets: vec![
                Net {
                    name: "a".into(),
                    width: 8,
                },
                Net {
                    name: "y".into(),
                    width: 8,
                },
            ],
            instances: vec![Instance {
                name: "not8".into(),
                cell: CellRef::Primitive {
                    name: "Not".into(),
                    parameters: serde_json::from_value(json!({"delay_ps":3,"width":8})).unwrap(),
                },
                connections: vec![
                    bus_pin("A", Direction::Input, "a"),
                    bus_pin("Y", Direction::Output, "y"),
                ],
            }],
        };
        let module_instance = |name: &str, input: &str, output: &str| Instance {
            name: name.into(),
            cell: CellRef::Module {
                name: "inv8".into(),
            },
            connections: vec![
                bus_pin("A", Direction::Input, input),
                bus_pin("Y", Direction::Output, output),
            ],
        };
        let top = Module {
            name: "top".into(),
            ports: vec![
                Port {
                    name: "A".into(),
                    direction: Direction::Input,
                    width: 8,
                    net: "a".into(),
                },
                Port {
                    name: "Y".into(),
                    direction: Direction::Output,
                    width: 8,
                    net: "y".into(),
                },
            ],
            nets: ["a", "mid", "y"]
                .map(|name| Net {
                    name: name.into(),
                    width: 8,
                })
                .into(),
            instances: vec![
                module_instance("first", "a", "mid"),
                module_instance("second", "mid", "y"),
            ],
        };
        let document = HierarchicalNetlist {
            format: FORMAT.into(),
            version: VERSION,
            top: "top".into(),
            modules: vec![top, inverter],
        };
        let inputs = HashMap::from([("A".into(), LogicBus::parse("0xA5", 8).unwrap())]);
        let result = simulate(&document, &inputs, 6);
        assert_eq!(result.outputs["Y"].display_value(), "0xA5");
    }

    #[test]
    fn hierarchical_session_preserves_multibit_dff_state_across_advances() {
        let data_pin = |pin: &str, direction: Direction, net: &str, width: u16| PinConnection {
            pin: pin.into(),
            direction,
            width,
            net: net.into(),
        };
        let register = Module {
            name: "reg8".into(),
            ports: vec![
                Port {
                    name: "D".into(),
                    direction: Direction::Input,
                    width: 8,
                    net: "d".into(),
                },
                Port {
                    name: "CLK".into(),
                    direction: Direction::Input,
                    width: 1,
                    net: "clk".into(),
                },
                Port {
                    name: "Q".into(),
                    direction: Direction::Output,
                    width: 8,
                    net: "q".into(),
                },
            ],
            nets: vec![
                Net {
                    name: "d".into(),
                    width: 8,
                },
                Net {
                    name: "clk".into(),
                    width: 1,
                },
                Net {
                    name: "q".into(),
                    width: 8,
                },
            ],
            instances: vec![Instance {
                name: "storage".into(),
                cell: CellRef::Primitive {
                    name: "Dff".into(),
                    parameters: serde_json::from_value(
                        json!({"delay_ps":2,"width":8,"state":"00000000","previous_clock":"0"}),
                    )
                    .unwrap(),
                },
                connections: vec![
                    data_pin("D", Direction::Input, "d", 8),
                    data_pin("CLK", Direction::Input, "clk", 1),
                    data_pin("Y", Direction::Output, "q", 8),
                ],
            }],
        };
        let top = Module {
            name: "top".into(),
            ports: vec![
                Port {
                    name: "D".into(),
                    direction: Direction::Input,
                    width: 8,
                    net: "d".into(),
                },
                Port {
                    name: "CLK".into(),
                    direction: Direction::Input,
                    width: 1,
                    net: "clk".into(),
                },
                Port {
                    name: "Q".into(),
                    direction: Direction::Output,
                    width: 8,
                    net: "q".into(),
                },
            ],
            nets: vec![
                Net {
                    name: "d".into(),
                    width: 8,
                },
                Net {
                    name: "clk".into(),
                    width: 1,
                },
                Net {
                    name: "q".into(),
                    width: 8,
                },
            ],
            instances: vec![Instance {
                name: "u_reg".into(),
                cell: CellRef::Module {
                    name: "reg8".into(),
                },
                connections: vec![
                    data_pin("D", Direction::Input, "d", 8),
                    data_pin("CLK", Direction::Input, "clk", 1),
                    data_pin("Q", Direction::Output, "q", 8),
                ],
            }],
        };
        let document = HierarchicalNetlist {
            format: FORMAT.into(),
            version: VERSION,
            top: "top".into(),
            modules: vec![top, register],
        };
        let mut session = document.compile_session().unwrap();
        let mut values = HashMap::from([
            ("D".into(), LogicBus::parse("0xA5", 8).unwrap()),
            ("CLK".into(), LogicBus::new(1, Logic4::Zero)),
        ]);
        session.advance_to(1, &values, 100).unwrap();
        values.insert("CLK".into(), LogicBus::new(1, Logic4::One));
        assert_eq!(
            session.advance_to(3, &values, 100).unwrap().outputs["Q"].display_value(),
            "0xA5"
        );
        values.insert("D".into(), LogicBus::parse("0x5A", 8).unwrap());
        assert_eq!(
            session.advance_to(5, &values, 100).unwrap().outputs["Q"].display_value(),
            "0xA5"
        );
        values.insert("CLK".into(), LogicBus::new(1, Logic4::Zero));
        session.advance_to(6, &values, 100).unwrap();
        values.insert("CLK".into(), LogicBus::new(1, Logic4::One));
        assert_eq!(
            session.advance_to(8, &values, 100).unwrap().outputs["Q"].display_value(),
            "0x5A"
        );
        assert_eq!(session.time(), 8);
    }

    #[test]
    fn automatic_clock_drives_tff_without_external_clock_input() {
        let one = Instance {
            name: "enable".into(),
            cell: CellRef::Primitive {
                name: "Const1".into(),
                parameters: serde_json::from_value(json!({"width":1})).unwrap(),
            },
            connections: vec![pin("Y", Direction::Output, "t")],
        };
        let clock = Instance {
            name: "clock".into(),
            cell: CellRef::Primitive {
                name: "Clock".into(),
                parameters: serde_json::from_value(json!({"period_ps":10,"width":1})).unwrap(),
            },
            connections: vec![pin("Y", Direction::Output, "clk")],
        };
        let toggle = Instance {
            name: "toggle".into(),
            cell: CellRef::Primitive {
                name: "Tff".into(),
                parameters: serde_json::from_value(
                    json!({"state":"0","previous_clock":"0","delay_ps":0,"width":1}),
                )
                .unwrap(),
            },
            connections: vec![
                pin("T", Direction::Input, "t"),
                pin("CLK", Direction::Input, "clk"),
                pin("Y", Direction::Output, "q"),
            ],
        };
        let top = Module {
            name: "top".into(),
            ports: vec![Port {
                name: "Q".into(),
                direction: Direction::Output,
                width: 1,
                net: "q".into(),
            }],
            nets: ["t", "clk", "q"]
                .map(|name| Net {
                    name: name.into(),
                    width: 1,
                })
                .into(),
            instances: vec![one, clock, toggle],
        };
        let document = HierarchicalNetlist {
            format: FORMAT.into(),
            version: VERSION,
            top: "top".into(),
            modules: vec![top],
        };
        let mut session = document.compile_session().unwrap();
        assert_eq!(
            session.advance_to(5, &HashMap::new(), 100).unwrap().outputs["Q"].bit(0),
            Logic4::One
        );
        assert_eq!(
            session
                .advance_to(15, &HashMap::new(), 100)
                .unwrap()
                .outputs["Q"]
                .bit(0),
            Logic4::Zero
        );
        let clock_times: Vec<_> = session.waveforms()["top.clk"]
            .iter()
            .map(|point| point.time_ps)
            .collect();
        assert_eq!(clock_times, vec![0, 5, 10, 15]);
        let q_values: Vec<_> = session.waveforms()["top.q"]
            .iter()
            .map(|point| point.value.bit(0))
            .collect();
        assert_eq!(q_values, vec![Logic4::Zero, Logic4::One, Logic4::Zero]);
    }

    #[test]
    fn hierarchical_ram_writes_on_rising_edge_and_reads_asynchronously() {
        let p = |pin: &str, direction: Direction, net: &str, width: u16| PinConnection {
            pin: pin.into(),
            direction,
            width,
            net: net.into(),
        };
        let ram=Instance{name:"memory".into(),cell:CellRef::Primitive{name:"Ram".into(),parameters:serde_json::from_value(json!({"address_width":2,"memory":["00010010"],"previous_clock":"0","delay_ps":0,"width":8})).unwrap()},connections:vec![p("ADDR",Direction::Input,"addr",2),p("DIN",Direction::Input,"din",8),p("WE",Direction::Input,"we",1),p("CLK",Direction::Input,"clk",1),p("Y",Direction::Output,"dout",8)]};
        let top = Module {
            name: "top".into(),
            ports: vec![
                Port {
                    name: "ADDR".into(),
                    direction: Direction::Input,
                    width: 2,
                    net: "addr".into(),
                },
                Port {
                    name: "DIN".into(),
                    direction: Direction::Input,
                    width: 8,
                    net: "din".into(),
                },
                Port {
                    name: "WE".into(),
                    direction: Direction::Input,
                    width: 1,
                    net: "we".into(),
                },
                Port {
                    name: "CLK".into(),
                    direction: Direction::Input,
                    width: 1,
                    net: "clk".into(),
                },
                Port {
                    name: "DOUT".into(),
                    direction: Direction::Output,
                    width: 8,
                    net: "dout".into(),
                },
            ],
            nets: vec![
                Net {
                    name: "addr".into(),
                    width: 2,
                },
                Net {
                    name: "din".into(),
                    width: 8,
                },
                Net {
                    name: "we".into(),
                    width: 1,
                },
                Net {
                    name: "clk".into(),
                    width: 1,
                },
                Net {
                    name: "dout".into(),
                    width: 8,
                },
            ],
            instances: vec![ram],
        };
        let document = HierarchicalNetlist {
            format: FORMAT.into(),
            version: VERSION,
            top: "top".into(),
            modules: vec![top],
        };
        let mut session = document.compile_session().unwrap();
        let mut values = HashMap::from([
            ("ADDR".into(), LogicBus::parse("1", 2).unwrap()),
            ("DIN".into(), LogicBus::parse("0xA5", 8).unwrap()),
            ("WE".into(), LogicBus::new(1, Logic4::One)),
            ("CLK".into(), LogicBus::new(1, Logic4::Zero)),
        ]);
        assert_eq!(
            session.advance_to(0, &values, 100).unwrap().outputs["DOUT"].display_value(),
            "0x00"
        );
        values.insert("CLK".into(), LogicBus::new(1, Logic4::One));
        assert_eq!(
            session.advance_to(1, &values, 100).unwrap().outputs["DOUT"].display_value(),
            "0xA5"
        );
    }

    #[test]
    fn hierarchical_vcd_preserves_scopes_ps_timestamps_and_four_state_buses() {
        let history = HashMap::from([
            (
                "top.u_core.data".into(),
                vec![
                    WavePoint {
                        time_ps: 0,
                        value: LogicBus::parse("0b10xz", 4).unwrap(),
                    },
                    WavePoint {
                        time_ps: 12,
                        value: LogicBus::parse("0b0101", 4).unwrap(),
                    },
                ],
            ),
            (
                "top.clock".into(),
                vec![
                    WavePoint {
                        time_ps: 0,
                        value: LogicBus::new(1, Logic4::Zero),
                    },
                    WavePoint {
                        time_ps: 5,
                        value: LogicBus::new(1, Logic4::One),
                    },
                ],
            ),
        ]);
        let path =
            std::env::temp_dir().join(format!("hifpga-{}-hierarchy.vcd", std::process::id()));
        write_hierarchy_vcd(&path, &history).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        let _ = std::fs::remove_file(path);
        assert!(text.contains("$timescale 1ps $end"));
        assert!(text.contains("$scope module top_0 $end"));
        assert!(text.contains("$scope module u_core_0 $end"));
        assert!(text.contains("$var wire 4"));
        assert!(text.contains("b10xz"));
        assert!(text.contains("#5"));
        assert!(text.contains("#12"));
    }
}
