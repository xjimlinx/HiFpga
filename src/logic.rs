use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Logic4 {
    Zero,
    One,
    X,
    #[default]
    Z,
}

impl Logic4 {
    pub fn from_bool(value: bool) -> Self {
        if value { Self::One } else { Self::Zero }
    }
    pub fn as_bool(self) -> Option<bool> {
        match self {
            Self::Zero => Some(false),
            Self::One => Some(true),
            _ => None,
        }
    }
    pub fn not(self) -> Self {
        match self {
            Self::Zero => Self::One,
            Self::One => Self::Zero,
            _ => Self::X,
        }
    }
    pub fn and(self, other: Self) -> Self {
        if self == Self::Zero || other == Self::Zero {
            Self::Zero
        } else if self == Self::One && other == Self::One {
            Self::One
        } else {
            Self::X
        }
    }
    pub fn or(self, other: Self) -> Self {
        if self == Self::One || other == Self::One {
            Self::One
        } else if self == Self::Zero && other == Self::Zero {
            Self::Zero
        } else {
            Self::X
        }
    }
    pub fn xor(self, other: Self) -> Self {
        match (self.as_bool(), other.as_bool()) {
            (Some(a), Some(b)) => Self::from_bool(a ^ b),
            _ => Self::X,
        }
    }
    pub fn resolve(drivers: impl IntoIterator<Item = Self>) -> Self {
        let mut result = Self::Z;
        for value in drivers {
            if value == Self::Z {
                continue;
            }
            result = match result {
                Self::Z => value,
                current if current == value => current,
                _ => Self::X,
            };
            if result == Self::X {
                break;
            }
        }
        result
    }
    pub fn symbol(self) -> &'static str {
        match self {
            Self::Zero => "0",
            Self::One => "1",
            Self::X => "X",
            Self::Z => "Z",
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct LogicBus(pub Vec<Logic4>);

impl LogicBus {
    pub fn new(width: usize, value: Logic4) -> Self {
        Self(vec![value; width])
    }
    pub fn width(&self) -> usize {
        self.0.len()
    }
    pub fn bit(&self, index: usize) -> Logic4 {
        self.0.get(index).copied().unwrap_or(Logic4::X)
    }
    pub fn map2(&self, other: &Self, f: impl Fn(Logic4, Logic4) -> Logic4) -> Self {
        let width = self.width().max(other.width());
        Self((0..width).map(|i| f(self.bit(i), other.bit(i))).collect())
    }
    pub fn resolve(buses: &[Self], width: usize) -> Self {
        Self(
            (0..width)
                .map(|i| Logic4::resolve(buses.iter().map(|b| b.bit(i))))
                .collect(),
        )
    }
    pub fn vcd_bits(&self) -> String {
        self.0
            .iter()
            .rev()
            .map(|v| match v {
                Logic4::Zero => '0',
                Logic4::One => '1',
                Logic4::X => 'x',
                Logic4::Z => 'z',
            })
            .collect()
    }
    pub fn display_value(&self) -> String {
        if self.width() == 1 {
            return self.bit(0).symbol().into();
        }
        if self.width() <= 64 && self.0.iter().all(|v| v.as_bool().is_some()) {
            let value = self.0.iter().enumerate().fold(0_u64, |acc, (i, v)| {
                acc | (((v.as_bool() == Some(true)) as u64) << i)
            });
            format!("0x{value:0width$X}", width = self.width().div_ceil(4))
        } else {
            format!("b{}", self.vcd_bits())
        }
    }
    pub fn parse(text: &str, width: usize) -> Result<Self, String> {
        let raw = text.trim().replace('_', "");
        if raw.is_empty() {
            return Err("常量不能为空".into());
        }
        let mut bits = Vec::new();
        if let Some(binary) = raw.strip_prefix("0b").or_else(|| raw.strip_prefix("0B")) {
            for ch in binary.chars().rev() {
                bits.push(match ch {
                    '0' => Logic4::Zero,
                    '1' => Logic4::One,
                    'x' | 'X' => Logic4::X,
                    'z' | 'Z' => Logic4::Z,
                    _ => return Err(format!("无效二进制字符：{ch}")),
                });
            }
        } else if let Some(hex) = raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X")) {
            for ch in hex.chars().rev() {
                match ch {
                    'x' | 'X' => bits.extend([Logic4::X; 4]),
                    'z' | 'Z' => bits.extend([Logic4::Z; 4]),
                    _ => {
                        let value = ch
                            .to_digit(16)
                            .ok_or_else(|| format!("无效十六进制字符：{ch}"))?;
                        for bit in 0..4 {
                            bits.push(Logic4::from_bool(value & (1 << bit) != 0));
                        }
                    }
                }
            }
        } else {
            let mut value = raw
                .parse::<u128>()
                .map_err(|_| "十进制常量无效；大于128 bit请使用十六进制".to_string())?;
            let count = (128 - value.leading_zeros() as usize).max(1);
            for _ in 0..count {
                bits.push(Logic4::from_bool(value & 1 != 0));
                value >>= 1;
            }
        }
        if bits.len() > width && bits[width..].iter().any(|v| *v != Logic4::Zero) {
            return Err(format!("常量超出 {width} bit 位宽"));
        }
        bits.resize(width, Logic4::Zero);
        bits.truncate(width);
        Ok(Self(bits))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn four_state_truth_and_resolution() {
        assert_eq!(Logic4::Zero.and(Logic4::X), Logic4::Zero);
        assert_eq!(Logic4::One.or(Logic4::Z), Logic4::One);
        assert_eq!(Logic4::resolve([Logic4::Z, Logic4::One]), Logic4::One);
        assert_eq!(Logic4::resolve([Logic4::Zero, Logic4::One]), Logic4::X);
    }
    #[test]
    fn buses_preserve_width() {
        let a = LogicBus(vec![Logic4::One, Logic4::Zero]);
        let b = LogicBus(vec![Logic4::One, Logic4::One]);
        assert_eq!(a.map2(&b, Logic4::xor).0, vec![Logic4::Zero, Logic4::One]);
    }
    #[test]
    fn parses_multiradix_and_four_state_literals() {
        assert_eq!(LogicBus::parse("0xA5", 8).unwrap().display_value(), "0xA5");
        assert_eq!(LogicBus::parse("0b10xz", 4).unwrap().vcd_bits(), "10xz");
        assert_eq!(LogicBus::parse("15", 8).unwrap().display_value(), "0x0F");
        assert!(LogicBus::parse("0x100", 8).is_err());
    }
}
