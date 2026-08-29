use crate::logic::{Logic4, LogicBus};
use std::cmp::{Ordering, Reverse};
use std::collections::{BinaryHeap, HashMap, HashSet};

pub type NetId = usize;
pub type DriverId = usize;
pub type Time = u64;
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NetChange {
    pub time: Time,
    pub net: NetId,
    pub value: LogicBus,
}

#[derive(Clone, Debug)]
pub enum GateOp {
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
    BitSelect(usize),
    Slice(usize),
    Concat2,
    Rom(Vec<LogicBus>),
    Dff {
        initial: LogicBus,
        initial_clock: Logic4,
    },
    Tff {
        initial: LogicBus,
        initial_clock: Logic4,
    },
    Jkff {
        initial: LogicBus,
        initial_clock: Logic4,
    },
    SrLatch {
        initial: LogicBus,
    },
    Ram {
        initial: Vec<LogicBus>,
        initial_clock: Logic4,
    },
}

impl GateOp {
    fn eval(&self, inputs: &[LogicBus], width: usize) -> LogicBus {
        let z = LogicBus::new(width, Logic4::Z);
        let a = inputs.first().unwrap_or(&z);
        let b = inputs.get(1).unwrap_or(&z);
        match self {
            Self::Buffer => a.clone(),
            Self::Not => LogicBus(a.0.iter().map(|v| v.not()).collect()),
            Self::And => a.map2(b, Logic4::and),
            Self::Nand => LogicBus(
                a.map2(b, Logic4::and)
                    .0
                    .into_iter()
                    .map(Logic4::not)
                    .collect(),
            ),
            Self::Or => a.map2(b, Logic4::or),
            Self::Nor => LogicBus(
                a.map2(b, Logic4::or)
                    .0
                    .into_iter()
                    .map(Logic4::not)
                    .collect(),
            ),
            Self::Xor => a.map2(b, Logic4::xor),
            Self::Xnor | Self::Equal => LogicBus(
                a.map2(b, Logic4::xor)
                    .0
                    .into_iter()
                    .map(Logic4::not)
                    .collect(),
            ),
            Self::Majority => {
                let c = inputs.get(2).unwrap_or(&z);
                LogicBus(
                    (0..width)
                        .map(|i| {
                            a.bit(i)
                                .and(b.bit(i))
                                .or(a.bit(i).and(c.bit(i)))
                                .or(b.bit(i).and(c.bit(i)))
                        })
                        .collect(),
                )
            }
            Self::Mux2 => match inputs.get(2).unwrap_or(&z).bit(0) {
                Logic4::Zero => a.clone(),
                Logic4::One => b.clone(),
                _ => a.map2(b, |x, y| if x == y { x } else { Logic4::X }),
            },
            Self::BitSelect(i) => LogicBus(vec![a.bit(*i)]),
            Self::Slice(start) => LogicBus((*start..*start + width).map(|i| a.bit(i)).collect()),
            Self::Concat2 => {
                let mut bits = a.0.clone();
                bits.extend_from_slice(&b.0);
                bits.resize(width, Logic4::X);
                bits.truncate(width);
                LogicBus(bits)
            }
            Self::Rom(words) => {
                let mut address = 0usize;
                for (i, bit) in a.0.iter().enumerate() {
                    match bit {
                        Logic4::One => address |= 1usize.checked_shl(i as u32).unwrap_or(0),
                        Logic4::Zero => {}
                        _ => return LogicBus::new(width, Logic4::X),
                    }
                }
                words
                    .get(address)
                    .cloned()
                    .unwrap_or_else(|| LogicBus::new(width, Logic4::X))
            }
            Self::Dff { .. }
            | Self::Tff { .. }
            | Self::Jkff { .. }
            | Self::SrLatch { .. }
            | Self::Ram { .. } => unreachable!("时序元件由有状态求值器处理"),
        }
    }
}

#[derive(Clone)]
enum ComponentState {
    Stateless,
    Dff {
        q: LogicBus,
        previous_clock: Logic4,
    },
    Tff {
        q: LogicBus,
        previous_clock: Logic4,
    },
    Jkff {
        q: LogicBus,
        previous_clock: Logic4,
    },
    SrLatch {
        q: LogicBus,
    },
    Ram {
        words: Vec<LogicBus>,
        previous_clock: Logic4,
    },
}
#[derive(Clone)]
struct Component {
    inputs: Vec<NetId>,
    output: NetId,
    driver: DriverId,
    op: GateOp,
    delay: Time,
    state: ComponentState,
}
#[derive(Clone, Eq, PartialEq)]
struct Event {
    time: Time,
    sequence: u64,
    net: NetId,
    driver: DriverId,
    value: LogicBus,
}
impl Ord for Event {
    fn cmp(&self, other: &Self) -> Ordering {
        (self.time, self.sequence).cmp(&(other.time, other.sequence))
    }
}
impl PartialOrd for Event {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

pub struct Simulator {
    time: Time,
    sequence: u64,
    nets: Vec<LogicBus>,
    drivers: HashMap<(NetId, DriverId), LogicBus>,
    components: Vec<Component>,
    fanout: Vec<Vec<usize>>,
    events: BinaryHeap<Reverse<Event>>,
}
impl Simulator {
    pub fn new() -> Self {
        Self {
            time: 0,
            sequence: 0,
            nets: vec![],
            drivers: HashMap::new(),
            components: vec![],
            fanout: vec![],
            events: BinaryHeap::new(),
        }
    }
    pub fn time(&self) -> Time {
        self.time
    }
    pub fn add_net(&mut self, width: usize) -> NetId {
        let id = self.nets.len();
        self.nets.push(LogicBus::new(width, Logic4::Z));
        self.fanout.push(vec![]);
        id
    }
    pub fn add_gate(
        &mut self,
        op: GateOp,
        inputs: Vec<NetId>,
        output: NetId,
        delay: Time,
    ) -> DriverId {
        let driver = self.components.len() + 1;
        let index = self.components.len();
        for &net in &inputs {
            self.fanout[net].push(index)
        }
        let width = self.nets[output].width();
        let state = match &op {
            GateOp::Dff {
                initial,
                initial_clock,
            } => ComponentState::Dff {
                q: fit_bus(initial, width, Logic4::X),
                previous_clock: *initial_clock,
            },
            GateOp::Tff {
                initial,
                initial_clock,
            } => ComponentState::Tff {
                q: fit_bus(initial, width, Logic4::X),
                previous_clock: *initial_clock,
            },
            GateOp::Jkff {
                initial,
                initial_clock,
            } => ComponentState::Jkff {
                q: fit_bus(initial, width, Logic4::X),
                previous_clock: *initial_clock,
            },
            GateOp::SrLatch { initial } => ComponentState::SrLatch {
                q: fit_bus(initial, width, Logic4::X),
            },
            GateOp::Ram {
                initial,
                initial_clock,
            } => ComponentState::Ram {
                words: initial
                    .iter()
                    .map(|word| fit_bus(word, width, Logic4::Zero))
                    .collect(),
                previous_clock: *initial_clock,
            },
            _ => ComponentState::Stateless,
        };
        self.components.push(Component {
            inputs,
            output,
            driver,
            op,
            delay,
            state,
        });
        driver
    }
    pub fn drive(&mut self, net: NetId, driver: DriverId, value: LogicBus, time: Time) {
        self.sequence += 1;
        self.events.push(Reverse(Event {
            time,
            sequence: self.sequence,
            net,
            driver,
            value,
        }));
    }
    pub fn value(&self, net: NetId) -> &LogicBus {
        &self.nets[net]
    }
    fn evaluate_component(&mut self, index: usize) -> LogicBus {
        let inputs: Vec<_> = self.components[index]
            .inputs
            .iter()
            .map(|&n| self.nets[n].clone())
            .collect();
        let width = self.nets[self.components[index].output].width();
        match &mut self.components[index].state {
            ComponentState::Stateless => self.components[index].op.eval(&inputs, width),
            ComponentState::Dff { q, previous_clock } => {
                let clock = input_bit(&inputs, 1);
                if rising(*previous_clock, clock) {
                    *q = fit_bus(
                        inputs.first().unwrap_or(&LogicBus::new(width, Logic4::Z)),
                        width,
                        Logic4::X,
                    )
                }
                *previous_clock = clock;
                q.clone()
            }
            ComponentState::Tff { q, previous_clock } => {
                let clock = input_bit(&inputs, 1);
                if rising(*previous_clock, clock) {
                    *q = q.map2(
                        inputs.first().unwrap_or(&LogicBus::new(width, Logic4::Z)),
                        Logic4::xor,
                    )
                }
                *previous_clock = clock;
                q.clone()
            }
            ComponentState::Jkff { q, previous_clock } => {
                let clock = input_bit(&inputs, 2);
                if rising(*previous_clock, clock) {
                    let j = inputs
                        .first()
                        .cloned()
                        .unwrap_or_else(|| LogicBus::new(width, Logic4::Z));
                    let k = inputs
                        .get(1)
                        .cloned()
                        .unwrap_or_else(|| LogicBus::new(width, Logic4::Z));
                    *q = LogicBus(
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
                *previous_clock = clock;
                q.clone()
            }
            ComponentState::SrLatch { q } => {
                let s = inputs
                    .first()
                    .cloned()
                    .unwrap_or_else(|| LogicBus::new(width, Logic4::Z));
                let r = inputs
                    .get(1)
                    .cloned()
                    .unwrap_or_else(|| LogicBus::new(width, Logic4::Z));
                *q = LogicBus(
                    (0..width)
                        .map(|bit| match (s.bit(bit), r.bit(bit)) {
                            (Logic4::Zero, Logic4::Zero) => q.bit(bit),
                            (Logic4::One, Logic4::Zero) => Logic4::One,
                            (Logic4::Zero, Logic4::One) => Logic4::Zero,
                            _ => Logic4::X,
                        })
                        .collect(),
                );
                q.clone()
            }
            ComponentState::Ram {
                words,
                previous_clock,
            } => {
                let clock = input_bit(&inputs, 3);
                if rising(*previous_clock, clock)
                    && input_bit(&inputs, 2) == Logic4::One
                    && let Some(address) = known_address(inputs.first())
                {
                    if address >= words.len() {
                        words.resize(address + 1, LogicBus::new(width, Logic4::Zero))
                    }
                    words[address] = fit_bus(
                        inputs.get(1).unwrap_or(&LogicBus::new(width, Logic4::Z)),
                        width,
                        Logic4::X,
                    )
                }
                *previous_clock = clock;
                known_address(inputs.first())
                    .and_then(|address| words.get(address).cloned())
                    .unwrap_or_else(|| LogicBus::new(width, Logic4::X))
            }
        }
    }
    pub fn initialize(&mut self) {
        for index in 0..self.components.len() {
            let value = self.evaluate_component(index);
            let (output, driver, delay) = {
                let c = &self.components[index];
                (c.output, c.driver, c.delay)
            };
            self.drive(output, driver, value, delay)
        }
    }
    pub fn run_until(&mut self, limit: Time, max_events: usize) -> Result<usize, String> {
        Ok(self.run_until_traced(limit, max_events, &[])?.0)
    }
    pub fn run_until_traced(
        &mut self,
        limit: Time,
        max_events: usize,
        watched: &[NetId],
    ) -> Result<(usize, Vec<NetChange>), String> {
        if limit < self.time {
            return Err(format!("不能从 {}ps 回退到 {limit}ps", self.time));
        }
        let watched: HashSet<_> = watched.iter().copied().collect();
        let mut changes = Vec::new();
        let mut processed = 0;
        while let Some(Reverse(event)) = self.events.peek() {
            if event.time > limit {
                break;
            }
            if processed >= max_events {
                return Err(format!(
                    "仿真未收敛：在 {limit}ps 前超过 {max_events} 个事件"
                ));
            }
            let Reverse(event) = self.events.pop().unwrap();
            self.time = event.time;
            self.drivers.insert((event.net, event.driver), event.value);
            let width = self.nets[event.net].width();
            let buses: Vec<_> = self
                .drivers
                .iter()
                .filter(|((net, _), _)| *net == event.net)
                .map(|(_, v)| v.clone())
                .collect();
            let resolved = LogicBus::resolve(&buses, width);
            if resolved != self.nets[event.net] {
                self.nets[event.net] = resolved.clone();
                if watched.contains(&event.net) {
                    changes.push(NetChange {
                        time: self.time,
                        net: event.net,
                        value: resolved,
                    })
                }
                for component_index in self.fanout[event.net].clone() {
                    let value = self.evaluate_component(component_index);
                    let (output, driver, delay) = {
                        let c = &self.components[component_index];
                        (c.output, c.driver, c.delay)
                    };
                    self.drive(output, driver, value, self.time + delay)
                }
            }
            processed += 1;
        }
        self.time = limit;
        Ok((processed, changes))
    }
}
fn fit_bus(bus: &LogicBus, width: usize, fill: Logic4) -> LogicBus {
    let mut bits = bus.0.clone();
    bits.resize(width, fill);
    bits.truncate(width);
    LogicBus(bits)
}
fn rising(previous: Logic4, current: Logic4) -> bool {
    previous == Logic4::Zero && current == Logic4::One
}
fn input_bit(inputs: &[LogicBus], index: usize) -> Logic4 {
    inputs.get(index).map(|bus| bus.bit(0)).unwrap_or(Logic4::Z)
}
fn known_address(bus: Option<&LogicBus>) -> Option<usize> {
    let mut address = 0usize;
    for (index, bit) in bus?.0.iter().enumerate() {
        match bit {
            Logic4::Zero => {}
            Logic4::One => address |= 1usize.checked_shl(index as u32)?,
            _ => return None,
        }
    }
    Some(address)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn gate_delay_is_observable() {
        let mut s = Simulator::new();
        let a = s.add_net(1);
        let y = s.add_net(1);
        s.add_gate(GateOp::Not, vec![a], y, 10);
        s.drive(a, 100, LogicBus::new(1, Logic4::Zero), 0);
        s.run_until(9, 100).unwrap();
        assert_eq!(s.value(y).bit(0), Logic4::Z);
        s.run_until(10, 100).unwrap();
        assert_eq!(s.value(y).bit(0), Logic4::One);
    }
    #[test]
    fn conflicting_drivers_produce_x() {
        let mut s = Simulator::new();
        let n = s.add_net(4);
        s.drive(n, 1, LogicBus::new(4, Logic4::Zero), 0);
        s.drive(n, 2, LogicBus::new(4, Logic4::One), 0);
        s.run_until(0, 10).unwrap();
        assert_eq!(s.value(n), &LogicBus::new(4, Logic4::X));
    }
    #[test]
    fn same_time_events_are_deterministic() {
        let mut s = Simulator::new();
        let n = s.add_net(1);
        s.drive(n, 1, LogicBus::new(1, Logic4::Zero), 5);
        s.drive(n, 1, LogicBus::new(1, Logic4::One), 5);
        s.run_until(5, 10).unwrap();
        assert_eq!(s.value(n).bit(0), Logic4::One);
    }
    #[test]
    fn dff_keeps_state_between_runs_and_captures_only_rising_edges() {
        let mut s = Simulator::new();
        let d = s.add_net(8);
        let clk = s.add_net(1);
        let q = s.add_net(8);
        s.add_gate(
            GateOp::Dff {
                initial: LogicBus::new(8, Logic4::Zero),
                initial_clock: Logic4::Zero,
            },
            vec![d, clk],
            q,
            2,
        );
        s.initialize();
        s.drive(d, 100, LogicBus::parse("0xA5", 8).unwrap(), 0);
        s.drive(clk, 101, LogicBus::new(1, Logic4::Zero), 0);
        s.run_until(1, 100).unwrap();
        s.drive(clk, 101, LogicBus::new(1, Logic4::One), 2);
        s.run_until(4, 100).unwrap();
        assert_eq!(s.value(q).display_value(), "0xA5");
        s.drive(d, 100, LogicBus::parse("0x5A", 8).unwrap(), 5);
        s.run_until(20, 100).unwrap();
        assert_eq!(s.value(q).display_value(), "0xA5");
    }
    #[test]
    fn jk_toggle_and_sr_illegal_state_follow_four_state_rules() {
        let mut s = Simulator::new();
        let j = s.add_net(1);
        let k = s.add_net(1);
        let clk = s.add_net(1);
        let q = s.add_net(1);
        let set = s.add_net(1);
        let reset = s.add_net(1);
        let latch = s.add_net(1);
        s.add_gate(
            GateOp::Jkff {
                initial: LogicBus::new(1, Logic4::Zero),
                initial_clock: Logic4::Zero,
            },
            vec![j, k, clk],
            q,
            0,
        );
        s.add_gate(
            GateOp::SrLatch {
                initial: LogicBus::new(1, Logic4::Zero),
            },
            vec![set, reset],
            latch,
            0,
        );
        s.initialize();
        for (net, driver) in [(j, 100), (k, 101), (clk, 102), (set, 103), (reset, 104)] {
            s.drive(
                net,
                driver,
                LogicBus::new(
                    1,
                    if net == clk {
                        Logic4::Zero
                    } else {
                        Logic4::One
                    },
                ),
                0,
            )
        }
        s.run_until(0, 100).unwrap();
        s.drive(clk, 102, LogicBus::new(1, Logic4::One), 1);
        s.run_until(1, 100).unwrap();
        assert_eq!(s.value(q).bit(0), Logic4::One);
        assert_eq!(s.value(latch).bit(0), Logic4::X);
    }
}
