use crate::devices::DeviceBus;
use crate::logic::{Logic4, LogicBus};
use std::collections::VecDeque;
use std::path::Path;

pub const HIRISC16_MEMORY_WORDS: usize = 4096;
pub const CPU_TRACE_LIMIT: usize = 100_000;

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CpuStop {
    Running,
    Halted,
    Fault(String),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CpuTrace {
    pub cycle: u64,
    pub pc: u16,
    pub instruction: u16,
    pub disassembly: String,
    pub register_write: Option<(u8, u16)>,
    pub memory_write: Option<(u16, u16)>,
    pub device_access: Option<DeviceAccess>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DeviceAccess {
    pub device_id: String,
    pub address: u16,
    pub value: u16,
    pub write: bool,
}

#[derive(Clone, Debug)]
pub struct HiRisc16 {
    pub registers: [u16; 16],
    pub pc: u16,
    pub memory: Vec<u16>,
    pub cycles: u64,
    pub stop: CpuStop,
    pub trace: VecDeque<CpuTrace>,
    pub devices: DeviceBus,
}

impl Default for HiRisc16 {
    fn default() -> Self {
        Self {
            registers: [0; 16],
            pc: 0,
            memory: vec![0; HIRISC16_MEMORY_WORDS],
            cycles: 0,
            stop: CpuStop::Running,
            trace: VecDeque::new(),
            devices: DeviceBus::default(),
        }
    }
}

impl HiRisc16 {
    pub fn load_program(&mut self, words: &[LogicBus]) -> Result<(), String> {
        if words.len() > HIRISC16_MEMORY_WORDS {
            return Err(format!(
                "程序有 {} 个字，HiRISC-16 程序空间仅有 {} 个字",
                words.len(),
                HIRISC16_MEMORY_WORDS
            ));
        }
        let decoded = words
            .iter()
            .enumerate()
            .map(|(address, word)| {
                bus_to_u16(word).map_err(|error| format!("地址 0x{address:03X}：{error}"))
            })
            .collect::<Result<Vec<_>, _>>()?;
        self.memory.fill(0);
        self.memory[..decoded.len()].copy_from_slice(&decoded);
        self.reset();
        Ok(())
    }

    pub fn reset(&mut self) {
        self.registers = [0; 16];
        self.pc = 0;
        self.cycles = 0;
        self.stop = CpuStop::Running;
        self.trace.clear();
        self.devices.reset();
    }

    pub fn step(&mut self) -> Result<&CpuTrace, String> {
        match &self.stop {
            CpuStop::Running => {}
            CpuStop::Halted => return Err("CPU 已停机；请复位后继续".into()),
            CpuStop::Fault(message) => return Err(format!("CPU 已故障：{message}")),
        }
        let pc = self.pc;
        let Some(&instruction) = self.memory.get(pc as usize) else {
            return self.fail(format!("PC 0x{pc:04X} 超出程序空间"));
        };
        let opcode = instruction >> 12;
        let rd = ((instruction >> 8) & 0xF) as usize;
        let rs = ((instruction >> 4) & 0xF) as usize;
        let imm8 = instruction as u8;
        let mut register_write = None;
        let mut memory_write = None;
        let mut device_access = None;
        let mut next_pc = pc.wrapping_add(1);
        let disassembly = match opcode {
            0x0 => "NOP".into(),
            0x1 => {
                let value = (imm8 as i8 as i16) as u16;
                self.registers[rd] = value;
                register_write = Some((rd as u8, value));
                format!("LDI R{rd}, {}", imm8 as i8)
            }
            0x2 => {
                let value = self.registers[rd].wrapping_add(self.registers[rs]);
                self.registers[rd] = value;
                register_write = Some((rd as u8, value));
                format!("ADD R{rd}, R{rs}")
            }
            0x3 => {
                let value = self.registers[rd].wrapping_sub(self.registers[rs]);
                self.registers[rd] = value;
                register_write = Some((rd as u8, value));
                format!("SUB R{rd}, R{rs}")
            }
            0x4 => {
                let value = self.registers[rd] & self.registers[rs];
                self.registers[rd] = value;
                register_write = Some((rd as u8, value));
                format!("AND R{rd}, R{rs}")
            }
            0x5 => {
                let value = self.registers[rd] | self.registers[rs];
                self.registers[rd] = value;
                register_write = Some((rd as u8, value));
                format!("OR R{rd}, R{rs}")
            }
            0x6 => {
                let value = self.registers[rd] ^ self.registers[rs];
                self.registers[rd] = value;
                register_write = Some((rd as u8, value));
                format!("XOR R{rd}, R{rs}")
            }
            0x7 => {
                let address = imm8 as u16;
                let value = match self.devices.read(address) {
                    Ok(Some((device_id, value))) => {
                        device_access = Some(DeviceAccess {
                            device_id,
                            address,
                            value,
                            write: false,
                        });
                        value
                    }
                    Ok(None) => self.memory[address as usize],
                    Err(error) => return self.fail(error),
                };
                self.registers[rd] = value;
                register_write = Some((rd as u8, value));
                format!("LD R{rd}, 0x{address:02X}")
            }
            0x8 => {
                let address = imm8 as u16;
                let value = self.registers[rd];
                match self.devices.write(address, value) {
                    Ok(Some(device_id)) => {
                        device_access = Some(DeviceAccess {
                            device_id,
                            address,
                            value,
                            write: true,
                        });
                    }
                    Ok(None) => {
                        self.memory[address as usize] = value;
                        memory_write = Some((address, value));
                    }
                    Err(error) => return self.fail(error),
                }
                format!("ST R{rd}, 0x{address:02X}")
            }
            0x9 => {
                let address = instruction & 0x0FFF;
                next_pc = address;
                format!("JMP 0x{address:03X}")
            }
            0xA => {
                let offset = imm8 as i8;
                if self.registers[rd] == 0 {
                    next_pc = next_pc.wrapping_add_signed(offset as i16);
                }
                format!("JZ R{rd}, {offset:+}")
            }
            0xF => {
                self.stop = CpuStop::Halted;
                "HALT".into()
            }
            _ => return self.fail(format!("PC 0x{pc:04X}：非法操作码 0x{opcode:X}")),
        };
        self.pc = next_pc;
        self.devices.tick(1);
        self.cycles += 1;
        if self.trace.len() == CPU_TRACE_LIMIT {
            self.trace.pop_front();
        }
        self.trace.push_back(CpuTrace {
            cycle: self.cycles,
            pc,
            instruction,
            disassembly,
            register_write,
            memory_write,
            device_access,
        });
        Ok(self.trace.back().unwrap())
    }

    pub fn export_vcd(&self, path: &Path) -> Result<(), String> {
        let mut out = String::from(
            "$date\n  generated by HiFPGA\n$end\n$version HiFPGA HiRISC-16 debugger $end\n$timescale 1ns $end\n$scope module cpu $end\n$var wire 16 ! pc $end\n$var wire 16 \" instruction $end\n$var wire 1 # halted $end\n$var wire 1 $ mmio_valid $end\n$var wire 1 % mmio_write $end\n$var wire 16 & mmio_address $end\n$var wire 16 ' mmio_value $end\n",
        );
        for index in 0..16 {
            out.push_str(&format!("$var wire 16 r{index:X} R{index} $end\n"));
        }
        out.push_str("$upscope $end\n$enddefinitions $end\n#0\nb0000000000000000 !\nb0000000000000000 \"\n0#\n0$\n0%\nb0000000000000000 &\nb0000000000000000 '\n");
        for index in 0..16 {
            out.push_str(&format!("b0000000000000000 r{index:X}\n"));
        }
        for trace in &self.trace {
            out.push_str(&format!(
                "#{}\nb{:016b} !\nb{:016b} \"\n",
                trace.cycle, trace.pc, trace.instruction
            ));
            out.push_str("0$\n");
            if let Some((register, value)) = trace.register_write {
                out.push_str(&format!("b{value:016b} r{register:X}\n"));
            }
            if let Some(access) = &trace.device_access {
                out.push_str(&format!(
                    "1$\n{}%\nb{:016b} &\nb{:016b} '\n",
                    u8::from(access.write),
                    access.address,
                    access.value
                ));
            }
            if trace.disassembly == "HALT" {
                out.push_str("1#\n");
            }
        }
        std::fs::write(path, out).map_err(|error| format!("CPU VCD 写入失败：{error}"))
    }

    fn fail<T>(&mut self, message: String) -> Result<T, String> {
        self.stop = CpuStop::Fault(message.clone());
        Err(message)
    }
}

fn bus_to_u16(bus: &LogicBus) -> Result<u16, String> {
    if bus.width() != 16 {
        return Err(format!("指令字宽为 {} bit，不是 16 bit", bus.width()));
    }
    let mut value = 0_u16;
    for (index, bit) in bus.0.iter().enumerate() {
        match bit {
            Logic4::Zero => {}
            Logic4::One => value |= 1 << index,
            Logic4::X | Logic4::Z => return Err("程序镜像含 X/Z 未知态".into()),
        }
    }
    Ok(value)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembler::{IsaDefinition, assemble};
    use crate::devices::DeviceModel;

    fn program(source: &str) -> HiRisc16 {
        let words = assemble(source, &IsaDefinition::hirisc16()).unwrap().words;
        let mut cpu = HiRisc16::default();
        cpu.load_program(&words).unwrap();
        cpu
    }

    #[test]
    fn executes_loop_relative_branch_and_halt() {
        let mut cpu =
            program("LDI R1, 3\nLDI R2, 1\nloop: SUB R1, R2\nJZ R1, done\nJMP loop\ndone: HALT");
        while cpu.stop == CpuStop::Running {
            cpu.step().unwrap();
        }
        assert_eq!(cpu.registers[1], 0);
        assert_eq!(cpu.cycles, 11);
        assert_eq!(cpu.stop, CpuStop::Halted);
    }

    #[test]
    fn load_store_and_wrapping_arithmetic_are_deterministic() {
        let mut cpu = program("LDI R1, -1\nLDI R2, 1\nADD R1, R2\nST R1, 0x80\nLD R3, 0x80\nHALT");
        while cpu.stop == CpuStop::Running {
            cpu.step().unwrap();
        }
        assert_eq!(cpu.registers[1], 0);
        assert_eq!(cpu.registers[3], 0);
        assert_eq!(cpu.memory[0x80], 0);
        assert_eq!(cpu.trace[3].memory_write, Some((0x80, 0)));
    }

    #[test]
    fn rejects_unknown_program_bits_and_illegal_opcodes() {
        let mut cpu = HiRisc16::default();
        assert!(cpu.load_program(&[LogicBus::new(16, Logic4::X)]).is_err());
        cpu.memory[0] = 0xB000;
        assert!(cpu.step().unwrap_err().contains("非法操作码"));
        assert!(matches!(cpu.stop, CpuStop::Fault(_)));
    }

    #[test]
    fn reset_keeps_memory_but_clears_execution_state() {
        let mut cpu = program("LDI R1, 5\nHALT");
        cpu.step().unwrap();
        cpu.reset();
        assert_eq!(cpu.registers, [0; 16]);
        assert_eq!(cpu.pc, 0);
        assert_eq!(cpu.memory[0], 0x1105);
        assert!(cpu.trace.is_empty());
    }

    #[test]
    fn exports_debug_trace_as_vcd() {
        let mut cpu = program("LDI R1, 5\nHALT");
        cpu.step().unwrap();
        cpu.step().unwrap();
        let path = std::env::temp_dir().join(format!("hifpga-cpu-{}.vcd", std::process::id()));
        cpu.export_vcd(&path).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        let _ = std::fs::remove_file(path);
        assert!(text.contains("$scope module cpu $end"));
        assert!(text.contains("b0000000000000101 r1"));
        assert!(text.contains("1#"));
    }

    #[test]
    fn load_store_route_through_mapped_devices_and_trace_mmio() {
        let mut cpu = program("LDI R1, 72\nST R1, 0xF0\nLD R2, 0xE0\nHALT");
        cpu.devices.write(0xE0, 0xA5).unwrap();
        while cpu.stop == CpuStop::Running {
            cpu.step().unwrap();
        }
        assert_eq!(cpu.registers[2], 0xA5);
        let display = cpu
            .devices
            .devices
            .iter()
            .find(|device| device.id == "display0")
            .unwrap();
        assert!(matches!(
            &display.model,
            DeviceModel::TextDisplay { cells, .. } if cells[0] == b'H'
        ));
        assert_eq!(
            cpu.trace[1].device_access.as_ref().unwrap().device_id,
            "display0"
        );
        assert!(cpu.trace[1].device_access.as_ref().unwrap().write);
        assert!(!cpu.trace[2].device_access.as_ref().unwrap().write);
    }

    #[test]
    fn bundled_mmio_experiment_is_reproducible() {
        let words = assemble(
            include_str!("../examples/hirisc16_mmio.asm"),
            &IsaDefinition::hirisc16(),
        )
        .unwrap()
        .words;
        let devices: DeviceBus =
            serde_json::from_str(include_str!("../examples/hirisc16_devices.json")).unwrap();
        devices.validate().unwrap();
        let mut cpu = HiRisc16 {
            devices,
            ..Default::default()
        };
        cpu.load_program(&words).unwrap();
        while cpu.stop == CpuStop::Running {
            cpu.step().unwrap();
        }
        let display = &cpu
            .devices
            .devices
            .iter()
            .find(|device| device.id == "display0")
            .unwrap()
            .model;
        assert!(matches!(display, DeviceModel::TextDisplay { cells, .. } if &cells[..2] == b"Hi"));
        assert_eq!(cpu.devices.read(0xE0).unwrap().unwrap().1, 0x55);
        assert_eq!(cpu.devices.read(0xE1).unwrap().unwrap().1, 0xFF);
    }

    #[test]
    fn cpu_cycles_drive_timer_and_uart_program_can_echo_input() {
        let mut cpu = program(
            "LDI R1, 4\nST R1, 0xE9\nLDI R1, 1\nST R1, 0xEA\nLD R2, 0xEC\nST R2, 0xEC\nHALT",
        );
        cpu.devices.uart_receive("uart0", b"Z").unwrap();
        while cpu.stop == CpuStop::Running {
            cpu.step().unwrap();
        }
        assert_eq!(cpu.registers[2], b'Z' as u16);
        assert_eq!(cpu.devices.read(0xEB).unwrap().unwrap().1, 1);
        let uart = cpu
            .devices
            .devices
            .iter()
            .find(|device| device.id == "uart0")
            .unwrap();
        assert!(matches!(&uart.model, DeviceModel::Uart { tx, .. } if tx == b"Z"));
    }
}
