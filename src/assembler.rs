use crate::logic::{Logic4, LogicBus};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

pub const ISA_FORMAT: &str = "hifpga-isa";
pub const ISA_VERSION: u32 = 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OperandKind {
    Register,
    Immediate,
    Address,
    Relative,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct OperandField {
    pub name: String,
    pub kind: OperandKind,
    pub lsb: u8,
    pub bits: u8,
    #[serde(default)]
    pub signed: bool,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct InstructionDef {
    pub mnemonic: String,
    pub encoding: u64,
    #[serde(default)]
    pub operands: Vec<OperandField>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct IsaDefinition {
    pub format: String,
    pub version: u32,
    pub name: String,
    pub word_bits: u8,
    pub registers: Vec<String>,
    pub instructions: Vec<InstructionDef>,
}

impl IsaDefinition {
    pub fn validate(&self) -> Result<(), String> {
        if self.format != ISA_FORMAT {
            return Err("不是 HiFPGA ISA 描述".into());
        }
        if self.version > ISA_VERSION {
            return Err(format!("ISA 版本 {} 过新", self.version));
        }
        if !(1..=64).contains(&self.word_bits) {
            return Err("指令字宽必须为 1～64 bit".into());
        }
        let word_mask = mask(self.word_bits);
        let mut mnemonics = HashSet::new();
        for instruction in &self.instructions {
            let mnemonic = instruction.mnemonic.to_ascii_uppercase();
            if mnemonic.is_empty() || !mnemonics.insert(mnemonic) {
                return Err(format!("指令助记符 {} 为空或重复", instruction.mnemonic));
            }
            if instruction.encoding & !word_mask != 0 {
                return Err(format!("指令 {} 的固定编码超出字宽", instruction.mnemonic));
            }
            let mut occupied = 0_u64;
            for operand in &instruction.operands {
                if operand.bits == 0
                    || operand.lsb as u16 + operand.bits as u16 > self.word_bits as u16
                {
                    return Err(format!(
                        "指令 {} 的操作数字段 {} 越界",
                        instruction.mnemonic, operand.name
                    ));
                }
                let field = mask(operand.bits) << operand.lsb;
                if occupied & field != 0 {
                    return Err(format!("指令 {} 的操作数字段重叠", instruction.mnemonic));
                }
                if instruction.encoding & field != 0 {
                    return Err(format!(
                        "指令 {} 的固定编码覆盖操作数字段 {}",
                        instruction.mnemonic, operand.name
                    ));
                }
                occupied |= field;
            }
        }
        Ok(())
    }
    pub fn hirisc16() -> Self {
        let field = |name: &str, kind, lsb, bits, signed| OperandField {
            name: name.into(),
            kind,
            lsb,
            bits,
            signed,
        };
        let instruction =
            |mnemonic: &str, opcode: u64, operands: Vec<OperandField>| InstructionDef {
                mnemonic: mnemonic.into(),
                encoding: opcode << 12,
                operands,
            };
        Self {
            format: ISA_FORMAT.into(),
            version: ISA_VERSION,
            name: "HiRISC-16".into(),
            word_bits: 16,
            registers: (0..16).map(|index| format!("R{index}")).collect(),
            instructions: vec![
                instruction("NOP", 0x0, vec![]),
                instruction(
                    "LDI",
                    0x1,
                    vec![
                        field("rd", OperandKind::Register, 8, 4, false),
                        field("imm", OperandKind::Immediate, 0, 8, true),
                    ],
                ),
                instruction(
                    "ADD",
                    0x2,
                    vec![
                        field("rd", OperandKind::Register, 8, 4, false),
                        field("rs", OperandKind::Register, 4, 4, false),
                    ],
                ),
                instruction(
                    "SUB",
                    0x3,
                    vec![
                        field("rd", OperandKind::Register, 8, 4, false),
                        field("rs", OperandKind::Register, 4, 4, false),
                    ],
                ),
                instruction(
                    "AND",
                    0x4,
                    vec![
                        field("rd", OperandKind::Register, 8, 4, false),
                        field("rs", OperandKind::Register, 4, 4, false),
                    ],
                ),
                instruction(
                    "OR",
                    0x5,
                    vec![
                        field("rd", OperandKind::Register, 8, 4, false),
                        field("rs", OperandKind::Register, 4, 4, false),
                    ],
                ),
                instruction(
                    "XOR",
                    0x6,
                    vec![
                        field("rd", OperandKind::Register, 8, 4, false),
                        field("rs", OperandKind::Register, 4, 4, false),
                    ],
                ),
                instruction(
                    "LD",
                    0x7,
                    vec![
                        field("rd", OperandKind::Register, 8, 4, false),
                        field("address", OperandKind::Address, 0, 8, false),
                    ],
                ),
                instruction(
                    "ST",
                    0x8,
                    vec![
                        field("rs", OperandKind::Register, 8, 4, false),
                        field("address", OperandKind::Address, 0, 8, false),
                    ],
                ),
                instruction(
                    "JMP",
                    0x9,
                    vec![field("address", OperandKind::Address, 0, 12, false)],
                ),
                instruction(
                    "JZ",
                    0xA,
                    vec![
                        field("rs", OperandKind::Register, 8, 4, false),
                        field("offset", OperandKind::Relative, 0, 8, true),
                    ],
                ),
                instruction("HALT", 0xF, vec![]),
            ],
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Diagnostic {
    pub line: usize,
    pub message: String,
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ListingLine {
    pub line: usize,
    pub address: usize,
    pub word: LogicBus,
    pub source: String,
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AssemblyResult {
    pub words: Vec<LogicBus>,
    pub listing: Vec<ListingLine>,
    pub symbols: HashMap<String, usize>,
}
#[derive(Clone)]
struct Statement {
    line: usize,
    address: usize,
    source: String,
    operation: String,
    operands: Vec<String>,
}

pub fn assemble(source: &str, isa: &IsaDefinition) -> Result<AssemblyResult, Vec<Diagnostic>> {
    if let Err(message) = isa.validate() {
        return Err(vec![Diagnostic { line: 0, message }]);
    }
    let mut diagnostics = Vec::new();
    let mut symbols = HashMap::new();
    let mut statements = Vec::new();
    let mut address = 0usize;
    let mut highest_address = 0usize;
    let mut occupied_addresses = HashMap::new();
    for (line_index, original) in source.lines().enumerate() {
        let line_number = line_index + 1;
        let clean = original
            .split("//")
            .next()
            .unwrap_or("")
            .split(';')
            .next()
            .unwrap_or("")
            .trim();
        if clean.is_empty() {
            continue;
        }
        let mut rest = clean;
        while let Some(colon) = rest.find(':') {
            let (left, right) = rest.split_at(colon);
            let label = left.trim();
            if label.is_empty()
                || label
                    .chars()
                    .any(|ch| !(ch == '_' || ch.is_ascii_alphanumeric()))
                || label.chars().next().is_some_and(|ch| ch.is_ascii_digit())
            {
                diagnostics.push(Diagnostic {
                    line: line_number,
                    message: format!("无效标签：{label}"),
                });
                break;
            }
            let key = label.to_ascii_uppercase();
            if symbols.insert(key, address).is_some() {
                diagnostics.push(Diagnostic {
                    line: line_number,
                    message: format!("标签重复：{label}"),
                });
            }
            rest = right[1..].trim();
            if rest.is_empty() {
                break;
            }
        }
        if rest.is_empty() {
            continue;
        }
        let mut pieces = rest.splitn(2, char::is_whitespace);
        let operation = pieces.next().unwrap().to_ascii_uppercase();
        let operands = pieces
            .next()
            .unwrap_or("")
            .split(',')
            .map(str::trim)
            .filter(|item| !item.is_empty())
            .map(str::to_owned)
            .collect::<Vec<_>>();
        if operation == ".ORG" {
            if operands.len() != 1 {
                diagnostics.push(Diagnostic {
                    line: line_number,
                    message: ".org 需要一个绝对字地址".into(),
                })
            } else {
                match parse_number(&operands[0]) {
                    Ok(value) if (0..=65535).contains(&value) => address = value as usize,
                    _ => diagnostics.push(Diagnostic {
                        line: line_number,
                        message: ".org 地址必须为 0～65535".into(),
                    }),
                }
            }
            continue;
        }
        if let Some(previous_line) = occupied_addresses.insert(address, line_number) {
            diagnostics.push(Diagnostic {
                line: line_number,
                message: format!("地址 0x{address:04X} 与第 {previous_line} 行重复；请检查 .org"),
            });
        }
        statements.push(Statement {
            line: line_number,
            address,
            source: clean.into(),
            operation,
            operands,
        });
        address = address.saturating_add(1);
        highest_address = highest_address.max(address);
        if address > 65536 {
            diagnostics.push(Diagnostic {
                line: line_number,
                message: "程序超过 65536 个字".into(),
            });
            break;
        }
    }
    if !diagnostics.is_empty() {
        return Err(diagnostics);
    }
    let definitions: HashMap<_, _> = isa
        .instructions
        .iter()
        .map(|instruction| (instruction.mnemonic.to_ascii_uppercase(), instruction))
        .collect();
    let mut words = vec![LogicBus::new(isa.word_bits as usize, Logic4::Zero); highest_address];
    let mut listing = Vec::new();
    for statement in statements {
        let encoded = if statement.operation == ".WORD" {
            if statement.operands.len() != 1 {
                Err(".word 需要一个值".into())
            } else {
                resolve_value(&statement.operands[0], &symbols)
                    .and_then(|value| encode_integer(value, isa.word_bits, value < 0))
            }
        } else {
            definitions
                .get(&statement.operation)
                .ok_or_else(|| format!("未知指令：{}", statement.operation))
                .and_then(|instruction| {
                    encode_instruction(
                        statement.address,
                        instruction,
                        &statement.operands,
                        isa,
                        &symbols,
                    )
                })
        };
        match encoded {
            Ok(word) => {
                let bus = bus_from_u64(word, isa.word_bits);
                words[statement.address] = bus.clone();
                listing.push(ListingLine {
                    line: statement.line,
                    address: statement.address,
                    word: bus,
                    source: statement.source,
                })
            }
            Err(message) => diagnostics.push(Diagnostic {
                line: statement.line,
                message,
            }),
        }
    }
    if diagnostics.is_empty() {
        Ok(AssemblyResult {
            words,
            listing,
            symbols,
        })
    } else {
        Err(diagnostics)
    }
}

fn encode_instruction(
    address: usize,
    instruction: &InstructionDef,
    operands: &[String],
    isa: &IsaDefinition,
    symbols: &HashMap<String, usize>,
) -> Result<u64, String> {
    if operands.len() != instruction.operands.len() {
        return Err(format!(
            "{} 需要 {} 个操作数，实际为 {}",
            instruction.mnemonic,
            instruction.operands.len(),
            operands.len()
        ));
    }
    let mut word = instruction.encoding;
    for (field, text) in instruction.operands.iter().zip(operands) {
        let value = match field.kind {
            OperandKind::Register => isa
                .registers
                .iter()
                .position(|register| register.eq_ignore_ascii_case(text))
                .map(|index| index as i64)
                .ok_or_else(|| format!("未知寄存器：{text}"))?,
            OperandKind::Immediate => resolve_value(text, symbols)?,
            OperandKind::Address => resolve_value(text, symbols)?,
            OperandKind::Relative => resolve_value(text, symbols)? - address as i64 - 1,
        };
        word |= encode_integer(value, field.bits, field.signed)? << field.lsb;
    }
    Ok(word)
}
fn resolve_value(text: &str, symbols: &HashMap<String, usize>) -> Result<i64, String> {
    parse_number(text).or_else(|_| {
        symbols
            .get(&text.to_ascii_uppercase())
            .map(|value| *value as i64)
            .ok_or_else(|| format!("未定义符号：{text}"))
    })
}
fn parse_number(text: &str) -> Result<i64, String> {
    let raw = text.trim().replace('_', "");
    let (negative, digits) = raw
        .strip_prefix('-')
        .map(|rest| (true, rest))
        .unwrap_or((false, raw.as_str()));
    let value = if let Some(hex) = digits
        .strip_prefix("0x")
        .or_else(|| digits.strip_prefix("0X"))
    {
        i64::from_str_radix(hex, 16)
    } else if let Some(binary) = digits
        .strip_prefix("0b")
        .or_else(|| digits.strip_prefix("0B"))
    {
        i64::from_str_radix(binary, 2)
    } else {
        digits.parse()
    }
    .map_err(|_| format!("无效数值：{text}"))?;
    Ok(if negative { -value } else { value })
}
fn encode_integer(value: i64, bits: u8, signed: bool) -> Result<u64, String> {
    let (minimum, maximum) = if signed {
        (-(1_i128 << (bits - 1)), (1_i128 << (bits - 1)) - 1)
    } else {
        (0, (1_i128 << bits) - 1)
    };
    let value128 = value as i128;
    if value128 < minimum || value128 > maximum {
        return Err(format!(
            "数值 {value} 超出 {} bit {}范围",
            bits,
            if signed { "有符号" } else { "无符号" }
        ));
    }
    Ok((value as u64) & mask(bits))
}
fn mask(bits: u8) -> u64 {
    if bits == 64 {
        u64::MAX
    } else {
        (1_u64 << bits) - 1
    }
}
fn bus_from_u64(value: u64, bits: u8) -> LogicBus {
    LogicBus(
        (0..bits)
            .map(|bit| Logic4::from_bool(value & (1_u64 << bit) != 0))
            .collect(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn hirisc16_two_pass_labels_relative_branches_and_listing() {
        let source = ".org 2\nstart: LDI R1, -1\nADD R1, R2\nJZ R1, start\n.word 0xBEEF";
        let result = assemble(source, &IsaDefinition::hirisc16()).unwrap();
        assert_eq!(result.symbols["START"], 2);
        assert_eq!(result.words.len(), 6);
        assert_eq!(result.words[2].display_value(), "0x11FF");
        assert_eq!(result.words[3].display_value(), "0x2120");
        assert_eq!(result.words[4].display_value(), "0xA1FD");
        assert_eq!(result.words[5].display_value(), "0xBEEF");
        assert_eq!(result.listing.len(), 4);
    }
    #[test]
    fn assembler_reports_duplicate_labels_bad_registers_and_range() {
        assert!(
            assemble("x: NOP\nx: NOP", &IsaDefinition::hirisc16()).unwrap_err()[0]
                .message
                .contains("重复")
        );
        let errors = assemble("LDI R20, 300", &IsaDefinition::hirisc16()).unwrap_err();
        assert!(errors.iter().any(|error| error.message.contains("寄存器")));
    }
    #[test]
    fn isa_validation_rejects_overlapping_fields() {
        let mut isa = IsaDefinition::hirisc16();
        isa.instructions[1].operands[1].lsb = 8;
        assert!(isa.validate().unwrap_err().contains("重叠"));
    }
    #[test]
    fn backward_org_keeps_highest_extent_and_rejects_overwrite() {
        let result = assemble(
            ".org 4\n.word 1\n.org 0\n.word -1",
            &IsaDefinition::hirisc16(),
        )
        .unwrap();
        assert_eq!(result.words.len(), 5);
        assert_eq!(result.words[0].display_value(), "0xFFFF");
        assert_eq!(result.words[4].display_value(), "0x0001");
        let errors = assemble(
            ".org 1\n.word 1\n.org 1\n.word 2",
            &IsaDefinition::hirisc16(),
        )
        .unwrap_err();
        assert!(errors[0].message.contains("地址"));
    }
    #[test]
    fn assembled_program_round_trips_through_hex_memory_image() {
        let result = assemble("LDI R1, 42\nHALT", &IsaDefinition::hirisc16()).unwrap();
        let path = std::env::temp_dir().join(format!(
            "hifpga-{}-assembled-program.hex",
            std::process::id()
        ));
        crate::memory_io::save_file(&path, &result.words, 16).unwrap();
        let restored = crate::memory_io::load_file(&path, 16, 256).unwrap();
        let _ = std::fs::remove_file(path);
        assert_eq!(&restored[..result.words.len()], result.words.as_slice());
        assert_eq!(restored.len(), 256);
        assert!(
            restored[result.words.len()..]
                .iter()
                .all(|word| word.display_value() == "0x0000")
        );
    }
}
