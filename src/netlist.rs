use crate::model::{Circuit, GateKind};
use serde::{Deserialize, Serialize};
use serde_json::{Map, Value, json};
use std::collections::{HashMap, HashSet};
use std::path::Path;

pub const FORMAT: &str = "hifpga-hierarchical-netlist";
pub const VERSION: u32 = 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Direction {
    Input,
    Output,
    Inout,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Port {
    pub name: String,
    pub direction: Direction,
    pub width: u16,
    pub net: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Net {
    pub name: String,
    pub width: u16,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "lowercase")]
pub enum CellRef {
    Primitive {
        name: String,
        #[serde(default)]
        parameters: Map<String, Value>,
    },
    Module {
        name: String,
    },
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PinConnection {
    pub pin: String,
    pub direction: Direction,
    pub width: u16,
    pub net: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Instance {
    pub name: String,
    pub cell: CellRef,
    pub connections: Vec<PinConnection>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Module {
    pub name: String,
    pub ports: Vec<Port>,
    pub nets: Vec<Net>,
    pub instances: Vec<Instance>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HierarchicalNetlist {
    pub format: String,
    pub version: u32,
    pub top: String,
    pub modules: Vec<Module>,
}

fn safe_name(text: &str, fallback: String) -> String {
    let source = if text.trim().is_empty() {
        fallback
    } else {
        text.trim().to_owned()
    };
    let mut result = String::new();
    for (index, ch) in source.chars().enumerate() {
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

fn unique(base: String, used: &mut HashSet<String>) -> String {
    if used.insert(base.clone()) {
        return base;
    }
    for suffix in 2.. {
        let candidate = format!("{base}_{suffix}");
        if used.insert(candidate.clone()) {
            return candidate;
        }
    }
    unreachable!()
}

fn pin_width(kind: GateKind, index: usize, node_width: u16, address_width: u8) -> u16 {
    if (kind == GateKind::Mux2 && index == 2)
        || (matches!(kind, GateKind::Dff | GateKind::Tff | GateKind::Jkff)
            && index + 1 == kind.inputs())
        || (kind == GateKind::Ram && index >= 2)
    {
        1
    } else if matches!(kind, GateKind::Rom | GateKind::Ram) && index == 0 {
        address_width.max(1) as u16
    } else {
        node_width.max(1)
    }
}

impl HierarchicalNetlist {
    pub fn import_library(&mut self, library: &Self) -> Result<String, String> {
        self.validate()?;
        library.validate()?;
        let mut used: HashSet<String> = self
            .modules
            .iter()
            .map(|module| module.name.clone())
            .collect();
        let mut mapping = HashMap::new();
        for module in &library.modules {
            let name = unique(safe_name(&module.name, "module".into()), &mut used);
            mapping.insert(module.name.clone(), name);
        }
        let imported_top = mapping[&library.top].clone();
        let mut additions = library.modules.clone();
        for module in &mut additions {
            module.name = mapping[&module.name].clone();
            for instance in &mut module.instances {
                if let CellRef::Module { name } = &mut instance.cell {
                    *name = mapping
                        .get(name)
                        .cloned()
                        .ok_or_else(|| format!("导入模块 {} 引用了库外模块 {name}", module.name))?
                }
            }
        }
        self.modules.extend(additions);
        self.validate()?;
        Ok(imported_top)
    }
    pub fn instantiate(
        &mut self,
        parent: &str,
        child: &str,
        requested_name: &str,
    ) -> Result<String, String> {
        self.validate()?;
        let child_module = self
            .modules
            .iter()
            .find(|module| module.name == child)
            .cloned()
            .ok_or_else(|| format!("模块 {child} 不存在"))?;
        if parent == child {
            return Err("模块不能直接实例化自身".into());
        }
        let parent_index = self
            .modules
            .iter()
            .position(|module| module.name == parent)
            .ok_or_else(|| format!("模块 {parent} 不存在"))?;
        let mut candidate = self.clone();
        let module = &mut candidate.modules[parent_index];
        let mut used_instances: HashSet<_> = module
            .instances
            .iter()
            .map(|instance| instance.name.clone())
            .collect();
        let instance_name = unique(
            safe_name(requested_name, format!("u_{child}")),
            &mut used_instances,
        );
        let mut used_nets: HashSet<_> = module.nets.iter().map(|net| net.name.clone()).collect();
        let mut connections = Vec::new();
        for port in &child_module.ports {
            let net_name = unique(
                safe_name(&format!("{}_{}", instance_name, port.name), "net".into()),
                &mut used_nets,
            );
            module.nets.push(Net {
                name: net_name.clone(),
                width: port.width,
            });
            connections.push(PinConnection {
                pin: port.name.clone(),
                direction: port.direction,
                width: port.width,
                net: net_name,
            });
        }
        module.instances.push(Instance {
            name: instance_name.clone(),
            cell: CellRef::Module { name: child.into() },
            connections,
        });
        candidate.validate()?;
        *self = candidate;
        Ok(instance_name)
    }
    pub fn rebind(
        &mut self,
        parent: &str,
        instance_name: &str,
        pin_name: &str,
        net_name: &str,
    ) -> Result<(), String> {
        let mut candidate = self.clone();
        let module = candidate
            .modules
            .iter_mut()
            .find(|module| module.name == parent)
            .ok_or_else(|| format!("模块 {parent} 不存在"))?;
        let width = module
            .nets
            .iter()
            .find(|net| net.name == net_name)
            .map(|net| net.width)
            .ok_or_else(|| format!("网络 {net_name} 不存在"))?;
        let instance = module
            .instances
            .iter_mut()
            .find(|instance| instance.name == instance_name)
            .ok_or_else(|| format!("实例 {instance_name} 不存在"))?;
        let pin = instance
            .connections
            .iter_mut()
            .find(|pin| pin.pin == pin_name)
            .ok_or_else(|| format!("实例 {instance_name} 没有引脚 {pin_name}"))?;
        if pin.width != width {
            return Err(format!(
                "引脚 {} 为 {} bit，网络 {} 为 {} bit",
                pin.pin, pin.width, net_name, width
            ));
        }
        pin.net = net_name.into();
        candidate.validate()?;
        *self = candidate;
        Ok(())
    }
    pub fn disconnect_pin(
        &mut self,
        module_name: &str,
        instance_name: &str,
        pin_name: &str,
    ) -> Result<String, String> {
        let mut candidate = self.clone();
        let module = candidate
            .modules
            .iter_mut()
            .find(|module| module.name == module_name)
            .ok_or_else(|| format!("模块 {module_name} 不存在"))?;
        let instance_index = module
            .instances
            .iter()
            .position(|instance| instance.name == instance_name)
            .ok_or_else(|| format!("实例 {instance_name} 不存在"))?;
        let pin_index = module.instances[instance_index]
            .connections
            .iter()
            .position(|pin| pin.pin == pin_name)
            .ok_or_else(|| format!("实例 {instance_name} 没有引脚 {pin_name}"))?;
        let width = module.instances[instance_index].connections[pin_index].width;
        let mut used: HashSet<_> = module.nets.iter().map(|net| net.name.clone()).collect();
        let net_name = unique(
            safe_name(
                &format!("{}_{}_disconnected", instance_name, pin_name),
                "net".into(),
            ),
            &mut used,
        );
        module.nets.push(Net {
            name: net_name.clone(),
            width,
        });
        module.instances[instance_index].connections[pin_index].net = net_name.clone();
        candidate.validate()?;
        *self = candidate;
        Ok(net_name)
    }
    pub fn rebind_port(
        &mut self,
        module_name: &str,
        port_name: &str,
        net_name: &str,
    ) -> Result<(), String> {
        let mut candidate = self.clone();
        let module = candidate
            .modules
            .iter_mut()
            .find(|module| module.name == module_name)
            .ok_or_else(|| format!("模块 {module_name} 不存在"))?;
        let width = module
            .nets
            .iter()
            .find(|net| net.name == net_name)
            .map(|net| net.width)
            .ok_or_else(|| format!("网络 {net_name} 不存在"))?;
        let port = module
            .ports
            .iter_mut()
            .find(|port| port.name == port_name)
            .ok_or_else(|| format!("端口 {port_name} 不存在"))?;
        if port.width != width {
            return Err(format!(
                "端口 {} 为 {} bit，网络 {} 为 {} bit",
                port.name, port.width, net_name, width
            ));
        }
        port.net = net_name.into();
        candidate.validate()?;
        *self = candidate;
        Ok(())
    }
    pub fn add_net(
        &mut self,
        module_name: &str,
        requested_name: &str,
        width: u16,
    ) -> Result<String, String> {
        if width == 0 {
            return Err("网络位宽必须大于 0".into());
        }
        let mut candidate = self.clone();
        let module = candidate
            .modules
            .iter_mut()
            .find(|module| module.name == module_name)
            .ok_or_else(|| format!("模块 {module_name} 不存在"))?;
        let mut used: HashSet<_> = module.nets.iter().map(|net| net.name.clone()).collect();
        let name = unique(safe_name(requested_name, "net".into()), &mut used);
        module.nets.push(Net {
            name: name.clone(),
            width,
        });
        candidate.validate()?;
        *self = candidate;
        Ok(name)
    }
    pub fn rename_net(
        &mut self,
        module_name: &str,
        old_name: &str,
        new_name: &str,
    ) -> Result<String, String> {
        let mut candidate = self.clone();
        let module = candidate
            .modules
            .iter_mut()
            .find(|module| module.name == module_name)
            .ok_or_else(|| format!("模块 {module_name} 不存在"))?;
        if !module.nets.iter().any(|net| net.name == old_name) {
            return Err(format!("网络 {old_name} 不存在"));
        }
        let name = safe_name(new_name, "net".into());
        if name != old_name && module.nets.iter().any(|net| net.name == name) {
            return Err(format!("网络名称 {name} 已存在"));
        }
        module
            .nets
            .iter_mut()
            .find(|net| net.name == old_name)
            .unwrap()
            .name = name.clone();
        for port in &mut module.ports {
            if port.net == old_name {
                port.net = name.clone()
            }
        }
        for instance in &mut module.instances {
            for pin in &mut instance.connections {
                if pin.net == old_name {
                    pin.net = name.clone()
                }
            }
        }
        candidate.validate()?;
        *self = candidate;
        Ok(name)
    }
    pub fn remove_net(&mut self, module_name: &str, net_name: &str) -> Result<(), String> {
        let mut candidate = self.clone();
        let module = candidate
            .modules
            .iter_mut()
            .find(|module| module.name == module_name)
            .ok_or_else(|| format!("模块 {module_name} 不存在"))?;
        if module.ports.iter().any(|port| port.net == net_name)
            || module
                .instances
                .iter()
                .flat_map(|instance| &instance.connections)
                .any(|pin| pin.net == net_name)
        {
            return Err(format!("网络 {net_name} 仍被端口或实例使用"));
        }
        let before = module.nets.len();
        module.nets.retain(|net| net.name != net_name);
        if module.nets.len() == before {
            return Err(format!("网络 {net_name} 不存在"));
        }
        candidate.validate()?;
        *self = candidate;
        Ok(())
    }
    pub fn remove_instance(
        &mut self,
        module_name: &str,
        instance_name: &str,
    ) -> Result<Vec<String>, String> {
        let mut candidate = self.clone();
        let module = candidate
            .modules
            .iter_mut()
            .find(|module| module.name == module_name)
            .ok_or_else(|| format!("模块 {module_name} 不存在"))?;
        let index = module
            .instances
            .iter()
            .position(|instance| instance.name == instance_name)
            .ok_or_else(|| format!("实例 {instance_name} 不存在"))?;
        let possible_orphans: HashSet<_> = module.instances[index]
            .connections
            .iter()
            .map(|pin| pin.net.clone())
            .collect();
        module.instances.remove(index);
        let used: HashSet<_> = module
            .ports
            .iter()
            .map(|port| port.net.clone())
            .chain(
                module
                    .instances
                    .iter()
                    .flat_map(|instance| instance.connections.iter().map(|pin| pin.net.clone())),
            )
            .collect();
        let removed: Vec<_> = possible_orphans
            .into_iter()
            .filter(|net| !used.contains(net))
            .collect();
        module.nets.retain(|net| !removed.contains(&net.name));
        candidate.validate()?;
        *self = candidate;
        Ok(removed)
    }
    pub fn add_port(
        &mut self,
        module_name: &str,
        requested_name: &str,
        direction: Direction,
        net_name: &str,
    ) -> Result<String, String> {
        let mut candidate = self.clone();
        let module = candidate
            .modules
            .iter_mut()
            .find(|module| module.name == module_name)
            .ok_or_else(|| format!("模块 {module_name} 不存在"))?;
        let width = module
            .nets
            .iter()
            .find(|net| net.name == net_name)
            .map(|net| net.width)
            .ok_or_else(|| format!("网络 {net_name} 不存在"))?;
        let mut used: HashSet<_> = module.ports.iter().map(|port| port.name.clone()).collect();
        let name = unique(safe_name(requested_name, "port".into()), &mut used);
        module.ports.push(Port {
            name: name.clone(),
            direction,
            width,
            net: net_name.into(),
        });
        candidate.validate()?;
        *self = candidate;
        Ok(name)
    }
    pub fn remove_port(&mut self, module_name: &str, port_name: &str) -> Result<(), String> {
        let mut candidate = self.clone();
        let module = candidate
            .modules
            .iter_mut()
            .find(|module| module.name == module_name)
            .ok_or_else(|| format!("模块 {module_name} 不存在"))?;
        let before = module.ports.len();
        module.ports.retain(|port| port.name != port_name);
        if module.ports.len() == before {
            return Err(format!("端口 {port_name} 不存在"));
        }
        candidate.validate()?;
        *self = candidate;
        Ok(())
    }
    pub fn from_selection(
        circuit: &Circuit,
        selection: &HashSet<crate::model::NodeId>,
        module_name: &str,
    ) -> Result<Self, String> {
        let extracted = circuit.extract_selection(selection)?;
        let mut document = Self::from_circuit(&extracted);
        let name = safe_name(module_name, "selected_module".into());
        document.top = name.clone();
        document.modules[0].name = name;
        document.validate()?;
        Ok(document)
    }
    pub fn from_circuit(circuit: &Circuit) -> Self {
        let mut used_nets = HashSet::new();
        let mut node_nets = HashMap::new();
        let mut nets = Vec::new();
        for node in &circuit.nodes {
            let name = unique(
                safe_name(&node.label, format!("n{}", node.id)),
                &mut used_nets,
            );
            node_nets.insert(node.id, name.clone());
            nets.push(Net {
                name,
                width: node.width.max(1),
            });
        }
        let mut used_ports = HashSet::new();
        let mut ports = Vec::new();
        for node in &circuit.nodes {
            if node.kind == GateKind::Input {
                ports.push(Port {
                    name: unique(
                        safe_name(&node.label, format!("input_{}", node.id)),
                        &mut used_ports,
                    ),
                    direction: Direction::Input,
                    width: node.width.max(1),
                    net: node_nets[&node.id].clone(),
                });
            } else if node.kind == GateKind::Output {
                let source = circuit
                    .wires
                    .iter()
                    .find(|wire| wire.to == node.id && wire.input == 0)
                    .and_then(|wire| node_nets.get(&wire.from))
                    .cloned()
                    .unwrap_or_else(|| node_nets[&node.id].clone());
                ports.push(Port {
                    name: unique(
                        safe_name(&node.label, format!("output_{}", node.id)),
                        &mut used_ports,
                    ),
                    direction: Direction::Output,
                    width: node.width.max(1),
                    net: source,
                });
            }
        }
        let mut used_instances = HashSet::new();
        let mut instances = Vec::new();
        for node in circuit
            .nodes
            .iter()
            .filter(|node| !matches!(node.kind, GateKind::Input | GateKind::Output))
        {
            let mut parameters = Map::new();
            parameters.insert("delay_ps".into(), json!(node.delay_ps));
            parameters.insert("width".into(), json!(node.width.max(1)));
            if node.kind == GateKind::Clock {
                parameters.insert("period_ms".into(), json!(node.clock_period_ms));
            }
            if matches!(node.kind, GateKind::BitSelect | GateKind::BusSlice) {
                parameters.insert("bit_index".into(), json!(node.bit_index));
            }
            if node.kind == GateKind::Constant {
                parameters.insert("value".into(), json!(node.source_text));
            }
            if matches!(node.kind, GateKind::Rom | GateKind::Ram) {
                parameters.insert("address_width".into(), json!(node.address_width.max(1)));
                parameters.insert(
                    "memory".into(),
                    json!(
                        node.memory
                            .iter()
                            .map(|word| word.vcd_bits())
                            .collect::<Vec<_>>()
                    ),
                );
            }
            if matches!(
                node.kind,
                GateKind::Dff | GateKind::Tff | GateKind::Jkff | GateKind::SrLatch | GateKind::Ram
            ) {
                parameters.insert("state".into(), json!(node.state_bus.vcd_bits()));
                parameters.insert(
                    "previous_clock".into(),
                    json!(node.prev_clock_logic.symbol()),
                );
            }
            let mut connections = Vec::new();
            for input in 0..node.kind.inputs() {
                if let Some(net) = circuit
                    .wires
                    .iter()
                    .find(|wire| wire.to == node.id && wire.input == input)
                    .and_then(|wire| node_nets.get(&wire.from))
                {
                    connections.push(PinConnection {
                        pin: node.kind.input_name(input).to_owned(),
                        direction: Direction::Input,
                        width: pin_width(node.kind, input, node.width, node.address_width),
                        net: net.clone(),
                    });
                }
            }
            connections.push(PinConnection {
                pin: "Y".into(),
                direction: Direction::Output,
                width: node.width.max(1),
                net: node_nets[&node.id].clone(),
            });
            instances.push(Instance {
                name: unique(
                    safe_name(&node.label, format!("u{}", node.id)),
                    &mut used_instances,
                ),
                cell: CellRef::Primitive {
                    name: format!("{:?}", node.kind),
                    parameters,
                },
                connections,
            });
        }
        Self {
            format: FORMAT.into(),
            version: VERSION,
            top: "top".into(),
            modules: vec![Module {
                name: "top".into(),
                ports,
                nets,
                instances,
            }],
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.format != FORMAT {
            return Err("层次网表格式标识不正确".into());
        }
        if self.version > VERSION {
            return Err(format!("层次网表版本 {} 过新", self.version));
        }
        let modules: HashMap<_, _> = self
            .modules
            .iter()
            .map(|module| (module.name.as_str(), module))
            .collect();
        if modules.len() != self.modules.len() {
            return Err("模块名称重复".into());
        }
        if !modules.contains_key(self.top.as_str()) {
            return Err(format!("顶层模块 {} 不存在", self.top));
        }
        for module in &self.modules {
            let nets: HashMap<_, _> = module
                .nets
                .iter()
                .map(|net| (net.name.as_str(), net.width))
                .collect();
            if nets.len() != module.nets.len() {
                return Err(format!("模块 {} 中网络名称重复", module.name));
            }
            if module.nets.iter().any(|net| net.width == 0) {
                return Err(format!("模块 {} 中存在 0 bit 网络", module.name));
            }
            let mut names = HashSet::new();
            for port in &module.ports {
                if !names.insert(port.name.as_str()) {
                    return Err(format!("模块 {} 中端口 {} 重复", module.name, port.name));
                }
                if port.width == 0 {
                    return Err(format!(
                        "模块 {} 的端口 {} 位宽为 0",
                        module.name, port.name
                    ));
                }
                if nets.get(port.net.as_str()) != Some(&port.width) {
                    return Err(format!(
                        "模块 {} 的端口 {} 网络不存在或位宽不符",
                        module.name, port.name
                    ));
                }
            }
            names.clear();
            for instance in &module.instances {
                if !names.insert(instance.name.as_str()) {
                    return Err(format!(
                        "模块 {} 中实例 {} 重复",
                        module.name, instance.name
                    ));
                }
                let mut pins = HashSet::new();
                for connection in &instance.connections {
                    if connection.width == 0 {
                        return Err(format!(
                            "实例 {} 的引脚 {} 位宽为 0",
                            instance.name, connection.pin
                        ));
                    }
                    if !pins.insert(connection.pin.as_str()) {
                        return Err(format!(
                            "实例 {} 的引脚 {} 重复",
                            instance.name, connection.pin
                        ));
                    }
                    if nets.get(connection.net.as_str()) != Some(&connection.width) {
                        return Err(format!(
                            "实例 {} 的引脚 {} 网络不存在或位宽不符",
                            instance.name, connection.pin
                        ));
                    }
                }
                if let CellRef::Module { name } = &instance.cell {
                    let child = modules.get(name.as_str()).ok_or_else(|| {
                        format!("实例 {} 引用不存在的模块 {}", instance.name, name)
                    })?;
                    if child.name == module.name {
                        return Err(format!("模块 {} 不能直接实例化自身", module.name));
                    }
                    for port in &child.ports {
                        let pin = instance
                            .connections
                            .iter()
                            .find(|pin| pin.pin == port.name)
                            .ok_or_else(|| {
                                format!("实例 {} 缺少端口 {}", instance.name, port.name)
                            })?;
                        if pin.width != port.width || pin.direction != port.direction {
                            return Err(format!(
                                "实例 {} 的端口 {} 方向或位宽不符",
                                instance.name, port.name
                            ));
                        }
                    }
                    if instance.connections.len() != child.ports.len() {
                        return Err(format!("实例 {} 含有模块未声明的端口", instance.name));
                    }
                }
            }
        }
        fn visit<'a>(
            name: &'a str,
            modules: &HashMap<&'a str, &'a Module>,
            active: &mut Vec<&'a str>,
            done: &mut HashSet<&'a str>,
        ) -> Result<(), String> {
            if let Some(start) = active.iter().position(|item| *item == name) {
                let mut cycle = active[start..].to_vec();
                cycle.push(name);
                return Err(format!("模块实例化形成递归环：{}", cycle.join(" → ")));
            }
            if done.contains(name) {
                return Ok(());
            }
            active.push(name);
            for instance in &modules[name].instances {
                if let CellRef::Module { name: child } = &instance.cell {
                    visit(child, modules, active, done)?;
                }
            }
            active.pop();
            done.insert(name);
            Ok(())
        }
        let mut done = HashSet::new();
        for module in &self.modules {
            visit(&module.name, &modules, &mut Vec::new(), &mut done)?;
        }
        Ok(())
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let text =
            std::fs::read_to_string(path).map_err(|error| format!("层次网表读取失败：{error}"))?;
        let document: Self =
            serde_json::from_str(&text).map_err(|error| format!("层次网表格式错误：{error}"))?;
        document.validate()?;
        Ok(document)
    }

    pub fn save(&self, path: &Path) -> Result<(), String> {
        self.validate()?;
        let text = serde_json::to_string_pretty(self)
            .map_err(|error| format!("层次网表序列化失败：{error}"))?;
        std::fs::write(path, text).map_err(|error| format!("层次网表写入失败：{error}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::logic::LogicBus;
    use egui::Pos2;

    #[test]
    fn flat_circuit_converts_without_losing_bus_or_memory_metadata() {
        let mut circuit = Circuit::default();
        let address = circuit.add(GateKind::Input, Pos2::ZERO);
        let rom = circuit.add(GateKind::Rom, Pos2::ZERO);
        let output = circuit.add(GateKind::Output, Pos2::ZERO);
        circuit.nodes[0].width = 4;
        circuit.nodes[1].width = 8;
        circuit.nodes[1].address_width = 4;
        circuit.nodes[1]
            .memory
            .push(LogicBus::parse("0xA5", 8).unwrap());
        circuit.nodes[2].width = 8;
        circuit.connect(address, rom, 0).unwrap();
        circuit.connect(rom, output, 0).unwrap();
        let netlist = HierarchicalNetlist::from_circuit(&circuit);
        netlist.validate().unwrap();
        let rom = &netlist.modules[0].instances[0];
        assert_eq!(
            rom.connections
                .iter()
                .find(|pin| pin.pin == "ADDR")
                .unwrap()
                .width,
            4
        );
        assert_eq!(
            rom.connections
                .iter()
                .find(|pin| pin.pin == "Y")
                .unwrap()
                .width,
            8
        );
        assert!(
            matches!(&rom.cell, CellRef::Primitive { parameters, .. } if parameters["memory"][0] == "10100101")
        );
    }

    #[test]
    fn multi_output_child_module_is_valid() {
        let child = Module {
            name: "splitter".into(),
            ports: vec![
                Port {
                    name: "A".into(),
                    direction: Direction::Input,
                    width: 8,
                    net: "a".into(),
                },
                Port {
                    name: "LOW".into(),
                    direction: Direction::Output,
                    width: 4,
                    net: "lo".into(),
                },
                Port {
                    name: "HIGH".into(),
                    direction: Direction::Output,
                    width: 4,
                    net: "hi".into(),
                },
            ],
            nets: vec![
                Net {
                    name: "a".into(),
                    width: 8,
                },
                Net {
                    name: "lo".into(),
                    width: 4,
                },
                Net {
                    name: "hi".into(),
                    width: 4,
                },
            ],
            instances: vec![],
        };
        let top = Module {
            name: "top".into(),
            ports: vec![],
            nets: vec![
                Net {
                    name: "bus".into(),
                    width: 8,
                },
                Net {
                    name: "low".into(),
                    width: 4,
                },
                Net {
                    name: "high".into(),
                    width: 4,
                },
            ],
            instances: vec![Instance {
                name: "u_split".into(),
                cell: CellRef::Module {
                    name: "splitter".into(),
                },
                connections: vec![
                    PinConnection {
                        pin: "A".into(),
                        direction: Direction::Input,
                        width: 8,
                        net: "bus".into(),
                    },
                    PinConnection {
                        pin: "LOW".into(),
                        direction: Direction::Output,
                        width: 4,
                        net: "low".into(),
                    },
                    PinConnection {
                        pin: "HIGH".into(),
                        direction: Direction::Output,
                        width: 4,
                        net: "high".into(),
                    },
                ],
            }],
        };
        let document = HierarchicalNetlist {
            format: FORMAT.into(),
            version: VERSION,
            top: "top".into(),
            modules: vec![top, child],
        };
        document.validate().unwrap();
    }

    #[test]
    fn validator_rejects_missing_module_and_width_mismatch() {
        let mut document = HierarchicalNetlist {
            format: FORMAT.into(),
            version: VERSION,
            top: "top".into(),
            modules: vec![Module {
                name: "top".into(),
                ports: vec![],
                nets: vec![Net {
                    name: "n".into(),
                    width: 8,
                }],
                instances: vec![Instance {
                    name: "u".into(),
                    cell: CellRef::Module {
                        name: "missing".into(),
                    },
                    connections: vec![],
                }],
            }],
        };
        assert!(document.validate().unwrap_err().contains("不存在"));
        document.modules[0].instances[0].cell = CellRef::Primitive {
            name: "BUF".into(),
            parameters: Map::new(),
        };
        document.modules[0].instances[0]
            .connections
            .push(PinConnection {
                pin: "A".into(),
                direction: Direction::Input,
                width: 4,
                net: "n".into(),
            });
        assert!(document.validate().unwrap_err().contains("位宽"));
    }

    #[test]
    fn validator_rejects_indirect_recursive_instantiation() {
        let module = |name: &str, child: &str| Module {
            name: name.into(),
            ports: vec![],
            nets: vec![],
            instances: vec![Instance {
                name: "u".into(),
                cell: CellRef::Module { name: child.into() },
                connections: vec![],
            }],
        };
        let document = HierarchicalNetlist {
            format: FORMAT.into(),
            version: VERSION,
            top: "a".into(),
            modules: vec![module("a", "b"), module("b", "c"), module("c", "a")],
        };
        assert!(document.validate().unwrap_err().contains("a → b → c → a"));
    }

    #[test]
    fn saved_netlist_loads_with_validation() {
        let document = HierarchicalNetlist::from_circuit(&Circuit::default());
        let path = std::env::temp_dir().join(format!("hifpga-{}-netlist.json", std::process::id()));
        document.save(&path).unwrap();
        let loaded = HierarchicalNetlist::load(&path).unwrap();
        let _ = std::fs::remove_file(path);
        assert_eq!(loaded, document);
    }

    #[test]
    fn selection_becomes_simulatable_module_with_merged_boundary_ports() {
        let mut circuit = Circuit::default();
        let external = circuit.add(GateKind::Input, Pos2::ZERO);
        let one = circuit.add(GateKind::Const1, Pos2::ZERO);
        let and_a = circuit.add(GateKind::And, Pos2::ZERO);
        let and_b = circuit.add(GateKind::And, Pos2::ZERO);
        let out_a = circuit.add(GateKind::Output, Pos2::ZERO);
        let out_b = circuit.add(GateKind::Output, Pos2::ZERO);
        for node in &mut circuit.nodes {
            node.width = 8;
            node.state_bus = LogicBus::new(8, crate::logic::Logic4::Zero)
        }
        circuit.connect(external, and_a, 0).unwrap();
        circuit.connect(one, and_a, 1).unwrap();
        circuit.connect(external, and_b, 0).unwrap();
        circuit.connect(one, and_b, 1).unwrap();
        circuit.connect(and_a, out_a, 0).unwrap();
        circuit.connect(and_b, out_b, 0).unwrap();
        let selection = HashSet::from([one, and_a, and_b]);
        let document =
            HierarchicalNetlist::from_selection(&circuit, &selection, "dual_and").unwrap();
        let module = &document.modules[0];
        assert_eq!(module.name, "dual_and");
        assert_eq!(
            module
                .ports
                .iter()
                .filter(|port| port.direction == Direction::Input)
                .count(),
            1,
            "同一外部网络的扇出应合并为一个输入端口"
        );
        assert_eq!(
            module
                .ports
                .iter()
                .filter(|port| port.direction == Direction::Output)
                .count(),
            2
        );
        assert_eq!(module.instances.len(), 3);
        document.validate().unwrap();
        let input_name = module
            .ports
            .iter()
            .find(|port| port.direction == Direction::Input)
            .unwrap()
            .name
            .clone();
        let mut session = document.compile_session().unwrap();
        let result = session
            .advance_to(
                0,
                &HashMap::from([(input_name, LogicBus::new(8, crate::logic::Logic4::One))]),
                100,
            )
            .unwrap();
        assert!(
            result
                .outputs
                .values()
                .all(|value| value.bit(0) == crate::logic::Logic4::One)
        );
    }
    #[test]
    fn imported_library_renames_collisions_and_instantiates_with_rebinding() {
        let p = |name: &str, direction: Direction, width: u16, net: &str| Port {
            name: name.into(),
            direction,
            width,
            net: net.into(),
        };
        let pin = |name: &str, direction: Direction, width: u16, net: &str| PinConnection {
            pin: name.into(),
            direction,
            width,
            net: net.into(),
        };
        let primitive = Module {
            name: "inv".into(),
            ports: vec![
                p("A", Direction::Input, 8, "a"),
                p("Y", Direction::Output, 8, "y"),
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
                name: "not".into(),
                cell: CellRef::Primitive {
                    name: "Not".into(),
                    parameters: serde_json::from_value(json!({"width":8,"delay_ps":0})).unwrap(),
                },
                connections: vec![
                    pin("A", Direction::Input, 8, "a"),
                    pin("Y", Direction::Output, 8, "y"),
                ],
            }],
        };
        let wrapper = Module {
            name: "wrapper".into(),
            ports: vec![
                p("A", Direction::Input, 8, "a"),
                p("Y", Direction::Output, 8, "y"),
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
                name: "u_inv".into(),
                cell: CellRef::Module { name: "inv".into() },
                connections: vec![
                    pin("A", Direction::Input, 8, "a"),
                    pin("Y", Direction::Output, 8, "y"),
                ],
            }],
        };
        let library = HierarchicalNetlist {
            format: FORMAT.into(),
            version: VERSION,
            top: "wrapper".into(),
            modules: vec![wrapper, primitive],
        };
        let host_top = Module {
            name: "top".into(),
            ports: vec![
                p("IN", Direction::Input, 8, "input"),
                p("OUT", Direction::Output, 8, "output"),
            ],
            nets: vec![
                Net {
                    name: "input".into(),
                    width: 8,
                },
                Net {
                    name: "output".into(),
                    width: 8,
                },
            ],
            instances: vec![],
        };
        let collision = Module {
            name: "inv".into(),
            ports: vec![],
            nets: vec![],
            instances: vec![],
        };
        let mut host = HierarchicalNetlist {
            format: FORMAT.into(),
            version: VERSION,
            top: "top".into(),
            modules: vec![host_top, collision],
        };
        let imported = host.import_library(&library).unwrap();
        assert_eq!(imported, "wrapper");
        let imported_inv = host
            .modules
            .iter()
            .find(|module| module.name == "wrapper")
            .unwrap();
        assert!(matches!(&imported_inv.instances[0].cell,CellRef::Module{name}if name=="inv_2"));
        let instance = host.instantiate("top", &imported, "core").unwrap();
        host.rebind("top", &instance, "A", "input").unwrap();
        host.rebind("top", &instance, "Y", "output").unwrap();
        let mut session = host.compile_session().unwrap();
        let result = session
            .advance_to(
                0,
                &HashMap::from([("IN".into(), LogicBus::parse("0x00", 8).unwrap())]),
                100,
            )
            .unwrap();
        assert_eq!(result.outputs["OUT"].display_value(), "0xFF");
    }
    #[test]
    fn structural_edits_propagate_references_and_remove_only_orphans() {
        let top = Module {
            name: "top".into(),
            ports: vec![Port {
                name: "IN".into(),
                direction: Direction::Input,
                width: 8,
                net: "bus".into(),
            }],
            nets: vec![
                Net {
                    name: "bus".into(),
                    width: 8,
                },
                Net {
                    name: "y".into(),
                    width: 8,
                },
            ],
            instances: vec![Instance {
                name: "buffer".into(),
                cell: CellRef::Primitive {
                    name: "Buffer".into(),
                    parameters: Map::new(),
                },
                connections: vec![
                    PinConnection {
                        pin: "A".into(),
                        direction: Direction::Input,
                        width: 8,
                        net: "bus".into(),
                    },
                    PinConnection {
                        pin: "Y".into(),
                        direction: Direction::Output,
                        width: 8,
                        net: "y".into(),
                    },
                ],
            }],
        };
        let child = Module {
            name: "child".into(),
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
            instances: vec![],
        };
        let mut document = HierarchicalNetlist {
            format: FORMAT.into(),
            version: VERSION,
            top: "top".into(),
            modules: vec![top, child],
        };
        assert_eq!(document.rename_net("top", "bus", "data").unwrap(), "data");
        assert_eq!(document.modules[0].ports[0].net, "data");
        assert_eq!(document.modules[0].instances[0].connections[0].net, "data");
        assert!(
            document
                .remove_net("top", "data")
                .unwrap_err()
                .contains("仍被")
        );
        let isolated = document.disconnect_pin("top", "buffer", "A").unwrap();
        assert_eq!(
            document.modules[0]
                .nets
                .iter()
                .find(|net| net.name == isolated)
                .unwrap()
                .width,
            8
        );
        let replacement = document.add_net("top", "replacement", 8).unwrap();
        document.rebind_port("top", "IN", &replacement).unwrap();
        document.remove_net("top", "data").unwrap();
        let scratch = document.add_net("top", "scratch", 16).unwrap();
        let port = document
            .add_port("top", "TRACE", Direction::Output, &scratch)
            .unwrap();
        assert!(document.remove_net("top", &scratch).is_err());
        document.remove_port("top", &port).unwrap();
        document.remove_net("top", &scratch).unwrap();
        let instance = document.instantiate("top", "child", "unit").unwrap();
        let automatic: Vec<_> = document.modules[0]
            .instances
            .iter()
            .find(|item| item.name == instance)
            .unwrap()
            .connections
            .iter()
            .map(|pin| pin.net.clone())
            .collect();
        let removed = document.remove_instance("top", &instance).unwrap();
        assert_eq!(removed.len(), 2);
        assert!(automatic.iter().all(|net| {
            !document.modules[0]
                .nets
                .iter()
                .any(|item| item.name == *net)
        }));
        document.validate().unwrap();
    }
}
