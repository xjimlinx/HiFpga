use serde::{Deserialize, Serialize};
use std::collections::{HashSet, VecDeque};

pub const DEVICE_BUS_FORMAT: &str = "hifpga-device-bus";
pub const DEVICE_BUS_VERSION: u32 = 1;

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum DeviceModel {
    Gpio {
        width: u8,
        value: u16,
        direction: u16,
    },
    TextDisplay {
        columns: u16,
        cells: Vec<u8>,
    },
    Timer {
        counter: u16,
        compare: u16,
        control: u16,
        pending: bool,
    },
    Uart {
        rx: VecDeque<u8>,
        tx: Vec<u8>,
    },
}

impl DeviceModel {
    pub fn register_count(&self) -> u16 {
        match self {
            Self::Gpio { .. } => 2,
            Self::TextDisplay { columns, .. } => *columns,
            Self::Timer { .. } => 4,
            Self::Uart { .. } => 3,
        }
    }

    pub fn reset(&mut self) {
        match self {
            Self::Gpio {
                value, direction, ..
            } => {
                *value = 0;
                *direction = 0;
            }
            Self::TextDisplay { columns, cells } => {
                cells.clear();
                cells.resize(*columns as usize, b' ');
            }
            Self::Timer {
                counter,
                control,
                pending,
                ..
            } => {
                *counter = 0;
                *control = 0;
                *pending = false;
            }
            Self::Uart { rx, tx } => {
                rx.clear();
                tx.clear();
            }
        }
    }

    fn validate(&self) -> Result<(), String> {
        match self {
            Self::Gpio { width, .. } if !(1..=16).contains(width) => {
                Err("GPIO 位宽必须为 1～16 bit".into())
            }
            Self::TextDisplay { columns, .. } if *columns == 0 => {
                Err("字符显示器宽度不能为 0".into())
            }
            _ => Ok(()),
        }
    }

    fn read(&mut self, offset: u16) -> Result<u16, String> {
        match self {
            Self::Gpio {
                width,
                value,
                direction,
            } => match offset {
                0 => Ok(*value & width_mask(*width)),
                1 => Ok(*direction & width_mask(*width)),
                _ => Err("GPIO 寄存器偏移无效".into()),
            },
            Self::TextDisplay { columns, cells } => {
                if offset >= *columns {
                    return Err("字符显示器偏移无效".into());
                }
                Ok(cells.get(offset as usize).copied().unwrap_or(b' ') as u16)
            }
            Self::Timer {
                counter,
                compare,
                control,
                pending,
            } => match offset {
                0 => Ok(*counter),
                1 => Ok(*compare),
                2 => Ok(*control),
                3 => Ok(u16::from(*pending)),
                _ => Err("定时器寄存器偏移无效".into()),
            },
            Self::Uart { rx, .. } => match offset {
                0 => Ok(rx.pop_front().unwrap_or(0) as u16),
                1 => Ok(u16::from(!rx.is_empty()) | 0b10),
                2 => Ok(rx.len().min(u16::MAX as usize) as u16),
                _ => Err("UART 寄存器偏移无效".into()),
            },
        }
    }

    fn write(&mut self, offset: u16, value: u16) -> Result<(), String> {
        match self {
            Self::Gpio {
                width,
                value: output,
                direction,
            } => match offset {
                0 => *output = value & width_mask(*width),
                1 => *direction = value & width_mask(*width),
                _ => return Err("GPIO 寄存器偏移无效".into()),
            },
            Self::TextDisplay { columns, cells } => {
                if offset >= *columns {
                    return Err("字符显示器偏移无效".into());
                }
                cells.resize(*columns as usize, b' ');
                cells[offset as usize] = value as u8;
            }
            Self::Timer {
                counter,
                compare,
                control,
                pending,
            } => match offset {
                0 => *counter = value,
                1 => *compare = value,
                2 => *control = value & 0b11,
                3 => {
                    if value & 1 != 0 {
                        *pending = false;
                    }
                }
                _ => return Err("定时器寄存器偏移无效".into()),
            },
            Self::Uart { rx, tx } => match offset {
                0 => tx.push(value as u8),
                1 => {
                    if value & 1 != 0 {
                        rx.clear();
                    }
                    if value & 2 != 0 {
                        tx.clear();
                    }
                }
                2 => return Err("UART RX 计数寄存器只读".into()),
                _ => return Err("UART 寄存器偏移无效".into()),
            },
        }
        Ok(())
    }

    fn tick(&mut self, cycles: u64) {
        let Self::Timer {
            counter,
            compare,
            control,
            pending,
        } = self
        else {
            return;
        };
        if *control & 1 == 0 || *compare == 0 || cycles == 0 {
            return;
        }
        let remaining = compare.saturating_sub(*counter) as u64;
        if cycles >= remaining.max(1) {
            *pending = true;
            if *control & 0b10 != 0 {
                *counter = ((cycles - remaining) % *compare as u64) as u16;
            } else {
                *counter = *compare;
                *control &= !1;
            }
        } else {
            *counter = counter.wrapping_add(cycles as u16);
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct MappedDevice {
    pub id: String,
    pub name: String,
    pub base: u16,
    pub model: DeviceModel,
}

impl MappedDevice {
    pub fn end_exclusive(&self) -> Option<u32> {
        (self.base as u32).checked_add(self.model.register_count() as u32)
    }

    pub fn contains(&self, address: u16) -> bool {
        address >= self.base && (address as u32) < self.end_exclusive().unwrap_or(u32::MAX)
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct DeviceBus {
    pub format: String,
    pub version: u32,
    pub devices: Vec<MappedDevice>,
}

impl Default for DeviceBus {
    fn default() -> Self {
        Self::hirisc16_lab()
    }
}

impl DeviceBus {
    pub fn hirisc16_lab() -> Self {
        Self {
            format: DEVICE_BUS_FORMAT.into(),
            version: DEVICE_BUS_VERSION,
            devices: vec![
                MappedDevice {
                    id: "gpio0".into(),
                    name: "GPIO/LED".into(),
                    base: 0x00E0,
                    model: DeviceModel::Gpio {
                        width: 8,
                        value: 0,
                        direction: 0,
                    },
                },
                MappedDevice {
                    id: "timer0".into(),
                    name: "周期定时器".into(),
                    base: 0x00E8,
                    model: DeviceModel::Timer {
                        counter: 0,
                        compare: 0,
                        control: 0,
                        pending: false,
                    },
                },
                MappedDevice {
                    id: "uart0".into(),
                    name: "UART 终端".into(),
                    base: 0x00EC,
                    model: DeviceModel::Uart {
                        rx: VecDeque::new(),
                        tx: Vec::new(),
                    },
                },
                MappedDevice {
                    id: "display0".into(),
                    name: "字符显示器".into(),
                    base: 0x00F0,
                    model: DeviceModel::TextDisplay {
                        columns: 16,
                        cells: vec![b' '; 16],
                    },
                },
            ],
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.format != DEVICE_BUS_FORMAT {
            return Err("不是 HiFPGA 设备总线配置".into());
        }
        if self.version > DEVICE_BUS_VERSION {
            return Err(format!("设备总线版本 {} 过新", self.version));
        }
        let mut ids = HashSet::new();
        for device in &self.devices {
            if device.id.trim().is_empty() || !ids.insert(device.id.clone()) {
                return Err(format!("设备 ID {} 为空或重复", device.id));
            }
            device
                .model
                .validate()
                .map_err(|error| format!("设备 {}：{error}", device.id))?;
            let end = device
                .end_exclusive()
                .ok_or_else(|| format!("设备 {} 地址溢出", device.id))?;
            if end > 0x1_0000 {
                return Err(format!("设备 {} 超出 16 bit 地址空间", device.id));
            }
        }
        for (index, left) in self.devices.iter().enumerate() {
            for right in self.devices.iter().skip(index + 1) {
                if (left.base as u32) < right.end_exclusive().unwrap()
                    && (right.base as u32) < left.end_exclusive().unwrap()
                {
                    return Err(format!("设备 {} 与 {} 地址范围重叠", left.id, right.id));
                }
            }
        }
        Ok(())
    }

    pub fn reset(&mut self) {
        for device in &mut self.devices {
            device.model.reset();
        }
    }

    pub fn read(&mut self, address: u16) -> Result<Option<(String, u16)>, String> {
        let Some(device) = self
            .devices
            .iter_mut()
            .find(|device| device.contains(address))
        else {
            return Ok(None);
        };
        device
            .model
            .read(address - device.base)
            .map(|value| Some((device.id.clone(), value)))
            .map_err(|error| format!("设备 {} 读取失败：{error}", device.id))
    }

    pub fn write(&mut self, address: u16, value: u16) -> Result<Option<String>, String> {
        let Some(device) = self
            .devices
            .iter_mut()
            .find(|device| device.contains(address))
        else {
            return Ok(None);
        };
        device
            .model
            .write(address - device.base, value)
            .map(|()| Some(device.id.clone()))
            .map_err(|error| format!("设备 {} 写入失败：{error}", device.id))
    }

    pub fn tick(&mut self, cycles: u64) {
        for device in &mut self.devices {
            device.model.tick(cycles);
        }
    }

    #[cfg(test)]
    pub fn uart_receive(&mut self, id: &str, bytes: &[u8]) -> Result<(), String> {
        let device = self
            .devices
            .iter_mut()
            .find(|device| device.id == id)
            .ok_or_else(|| format!("找不到设备 {id}"))?;
        let DeviceModel::Uart { rx, .. } = &mut device.model else {
            return Err(format!("设备 {id} 不是 UART"));
        };
        rx.extend(bytes.iter().copied());
        Ok(())
    }

    #[cfg(test)]
    pub fn clear_uart_output(&mut self, id: &str) -> Result<(), String> {
        let device = self
            .devices
            .iter_mut()
            .find(|device| device.id == id)
            .ok_or_else(|| format!("找不到设备 {id}"))?;
        let DeviceModel::Uart { tx, .. } = &mut device.model else {
            return Err(format!("设备 {id} 不是 UART"));
        };
        tx.clear();
        Ok(())
    }
}

fn width_mask(width: u8) -> u16 {
    if width == 16 {
        u16::MAX
    } else {
        (1_u16 << width) - 1
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validates_address_ranges_and_duplicate_ids() {
        let mut bus = DeviceBus::hirisc16_lab();
        bus.validate().unwrap();
        bus.devices[1].base = 0xE1;
        assert!(bus.validate().unwrap_err().contains("重叠"));
        bus.devices[1].base = 0xF0;
        bus.devices[1].id = "gpio0".into();
        assert!(bus.validate().unwrap_err().contains("重复"));
    }

    #[test]
    fn gpio_and_display_have_deterministic_read_write_reset() {
        let mut bus = DeviceBus::hirisc16_lab();
        assert_eq!(bus.write(0xE0, 0x01FF).unwrap(), Some("gpio0".into()));
        assert_eq!(bus.read(0xE0).unwrap().unwrap().1, 0x00FF);
        bus.write(0xF0, b'H' as u16).unwrap();
        assert_eq!(bus.read(0xF0).unwrap().unwrap().1, b'H' as u16);
        assert_eq!(bus.read(0x20).unwrap(), None);
        bus.reset();
        assert_eq!(bus.read(0xE0).unwrap().unwrap().1, 0);
        assert_eq!(bus.read(0xF0).unwrap().unwrap().1, b' ' as u16);
    }

    #[test]
    fn configuration_round_trips_as_versioned_json() {
        let bus = DeviceBus::hirisc16_lab();
        let text = serde_json::to_string_pretty(&bus).unwrap();
        let restored: DeviceBus = serde_json::from_str(&text).unwrap();
        restored.validate().unwrap();
        assert_eq!(restored, bus);
        assert!(text.contains(DEVICE_BUS_FORMAT));
    }

    #[test]
    fn timer_advances_by_cycles_and_supports_one_shot_and_periodic_modes() {
        let mut bus = DeviceBus::hirisc16_lab();
        bus.write(0xE9, 3).unwrap();
        bus.write(0xEA, 1).unwrap();
        bus.tick(2);
        assert_eq!(bus.read(0xE8).unwrap().unwrap().1, 2);
        assert_eq!(bus.read(0xEB).unwrap().unwrap().1, 0);
        bus.tick(1);
        assert_eq!(bus.read(0xEB).unwrap().unwrap().1, 1);
        assert_eq!(bus.read(0xEA).unwrap().unwrap().1 & 1, 0);
        bus.write(0xEB, 1).unwrap();
        bus.write(0xE8, 0).unwrap();
        bus.write(0xEA, 0b11).unwrap();
        bus.tick(8);
        assert_eq!(bus.read(0xE8).unwrap().unwrap().1, 2);
        assert_eq!(bus.read(0xEB).unwrap().unwrap().1, 1);
    }

    #[test]
    fn uart_rx_read_has_fifo_side_effect_and_tx_is_captured() {
        let mut bus = DeviceBus::hirisc16_lab();
        bus.uart_receive("uart0", b"OK").unwrap();
        assert_eq!(bus.read(0xED).unwrap().unwrap().1 & 1, 1);
        assert_eq!(bus.read(0xEC).unwrap().unwrap().1, b'O' as u16);
        assert_eq!(bus.read(0xEE).unwrap().unwrap().1, 1);
        bus.write(0xEC, b'!'.into()).unwrap();
        let uart = bus
            .devices
            .iter()
            .find(|device| device.id == "uart0")
            .unwrap();
        assert!(matches!(&uart.model, DeviceModel::Uart { tx, .. } if tx == b"!"));
        bus.clear_uart_output("uart0").unwrap();
        assert!(matches!(&bus.devices[2].model, DeviceModel::Uart { tx, .. } if tx.is_empty()));
    }
}
