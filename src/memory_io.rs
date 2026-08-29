use crate::logic::{Logic4, LogicBus};
use std::fmt::Write as _;
use std::path::Path;

fn fit(mut bus: LogicBus, width: usize) -> LogicBus {
    bus.0.resize(width, Logic4::Zero);
    bus.0.truncate(width);
    bus
}

pub fn load_hex_text(text: &str, width: usize, depth: usize) -> Result<Vec<LogicBus>, String> {
    let mut words = vec![LogicBus::new(width, Logic4::Zero); depth];
    let mut address = 0usize;
    for (raw_line, line_number) in text.lines().zip(1..) {
        let line = raw_line.split("//").next().unwrap_or("");
        for token in line.split_whitespace() {
            if let Some(hex_address) = token.strip_prefix('@') {
                address = usize::from_str_radix(hex_address, 16)
                    .map_err(|_| format!("第 {line_number} 行地址无效：{token}"))?;
                continue;
            }
            if address >= depth {
                return Err(format!("第 {line_number} 行超出存储深度 {depth}"));
            }
            words[address] = fit(
                LogicBus::parse(&format!("0x{token}"), width)
                    .map_err(|e| format!("第 {line_number} 行：{e}"))?,
                width,
            );
            address += 1;
        }
    }
    Ok(words)
}

pub fn load_binary(bytes: &[u8], width: usize, depth: usize) -> Result<Vec<LogicBus>, String> {
    let bytes_per_word = width.div_ceil(8);
    if bytes.len() > depth * bytes_per_word {
        return Err(format!(
            "二进制文件需要 {} 个字，超过深度 {depth}",
            bytes.len().div_ceil(bytes_per_word)
        ));
    }
    let mut words = vec![LogicBus::new(width, Logic4::Zero); depth];
    for (word_index, chunk) in bytes.chunks(bytes_per_word).enumerate() {
        let mut bits = Vec::with_capacity(width);
        for byte in chunk {
            for bit in 0..8 {
                bits.push(Logic4::from_bool(byte & (1 << bit) != 0));
            }
        }
        bits.resize(width, Logic4::Zero);
        bits.truncate(width);
        words[word_index] = LogicBus(bits);
    }
    Ok(words)
}

fn hex_word(bus: &LogicBus) -> String {
    let mut result = String::new();
    for nibble in bus.0.chunks(4).rev() {
        if nibble.iter().all(|v| *v == Logic4::X) {
            result.push('x')
        } else if nibble.iter().all(|v| *v == Logic4::Z) {
            result.push('z')
        } else if nibble.iter().any(|v| v.as_bool().is_none()) {
            result.push('x')
        } else {
            let value = nibble.iter().enumerate().fold(0u8, |a, (i, v)| {
                a | (((v.as_bool() == Some(true)) as u8) << i)
            });
            result.push(char::from_digit(value as u32, 16).unwrap())
        }
    }
    result
}
pub fn save_hex_text(words: &[LogicBus]) -> String {
    let mut out = String::from("@00000000\n");
    for word in words {
        writeln!(out, "{}", hex_word(word)).unwrap()
    }
    out
}
pub fn save_binary(words: &[LogicBus], width: usize) -> Result<Vec<u8>, String> {
    let bytes_per_word = width.div_ceil(8);
    let mut out = Vec::with_capacity(words.len() * bytes_per_word);
    for (index, word) in words.iter().enumerate() {
        if word.0.iter().any(|v| v.as_bool().is_none()) {
            return Err(format!("地址 0x{index:X} 含 X/Z，不能导出原始二进制"));
        }
        for byte_index in 0..bytes_per_word {
            let mut byte = 0u8;
            for bit in 0..8 {
                let index = byte_index * 8 + bit;
                if index < width && word.bit(index) == Logic4::One {
                    byte |= 1 << bit
                }
            }
            out.push(byte);
        }
    }
    Ok(out)
}
pub fn load_file(path: &Path, width: usize, depth: usize) -> Result<Vec<LogicBus>, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("内存文件读取失败：{e}"))?;
    if path
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("bin"))
    {
        load_binary(&bytes, width, depth)
    } else {
        let text = String::from_utf8(bytes).map_err(|_| "HEX文件不是有效UTF-8文本".to_string())?;
        load_hex_text(&text, width, depth)
    }
}
pub fn save_file(path: &Path, words: &[LogicBus], width: usize) -> Result<(), String> {
    if path
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("bin"))
    {
        std::fs::write(path, save_binary(words, width)?).map_err(|e| format!("BIN写入失败：{e}"))
    } else {
        std::fs::write(path, save_hex_text(words)).map_err(|e| format!("HEX写入失败：{e}"))
    }
}
pub fn editor_text(words: &[LogicBus]) -> String {
    words
        .iter()
        .map(LogicBus::display_value)
        .collect::<Vec<_>>()
        .join("\n")
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn readmemh_addresses_and_four_state() {
        let words = load_hex_text("@1\nA5\nxx\nzz", 8, 5).unwrap();
        assert_eq!(words[0].display_value(), "0x00");
        assert_eq!(words[1].display_value(), "0xA5");
        assert_eq!(words[2], LogicBus::new(8, Logic4::X));
        assert_eq!(words[3], LogicBus::new(8, Logic4::Z));
    }
    #[test]
    fn binary_is_little_endian_per_word() {
        let words = load_binary(&[0x34, 0x12, 0xCD, 0xAB], 16, 2).unwrap();
        assert_eq!(words[0].display_value(), "0x1234");
        assert_eq!(words[1].display_value(), "0xABCD");
        assert_eq!(
            save_binary(&words, 16).unwrap(),
            vec![0x34, 0x12, 0xCD, 0xAB]
        );
    }
    #[test]
    fn binary_rejects_unknown_bits() {
        assert!(
            save_binary(&[LogicBus::new(8, Logic4::X)], 8)
                .unwrap_err()
                .contains("X/Z")
        );
    }
}
