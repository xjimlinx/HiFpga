use crate::model::{Circuit, GateKind, Node, NodeId};
use std::fmt::Write as _;
use std::path::Path;

fn ident(text: &str, fallback: &str, id: NodeId) -> String {
    let base = if text.trim().is_empty() {
        fallback
    } else {
        text
    };
    let mut out = String::new();
    for (ch_index, ch) in base.chars().enumerate() {
        if (ch == '_' || ch.is_ascii_alphanumeric()) && !(ch_index == 0 && ch.is_ascii_digit()) {
            out.push(ch)
        } else {
            out.push('_')
        }
    }
    if out.is_empty() {
        out.push_str(fallback)
    }
    format!("{out}_{id}")
}
fn net(node: &Node) -> String {
    ident(
        &node.label,
        match node.kind {
            GateKind::Input => "in",
            GateKind::Output => "out",
            _ => "n",
        },
        node.id,
    )
}
fn range(width: u16) -> String {
    if width <= 1 {
        "".into()
    } else {
        format!(" [{}:0]", width - 1)
    }
}
fn input(c: &Circuit, node: &Node, index: usize) -> String {
    c.wires
        .iter()
        .find(|w| w.to == node.id && w.input == index)
        .and_then(|w| c.nodes.iter().find(|n| n.id == w.from))
        .map(net)
        .unwrap_or_else(|| format!("{}'bz", node.width.max(1)))
}

pub fn system_verilog(c: &Circuit) -> String {
    let ports: Vec<_> = c
        .nodes
        .iter()
        .filter(|n| matches!(n.kind, GateKind::Input | GateKind::Output))
        .collect();
    let mut out = String::from("`timescale 1ps/1ps\n\nmodule hifpga_top(\n");
    for (i, n) in ports.iter().enumerate() {
        writeln!(
            out,
            "    {}{}",
            net(n),
            if i + 1 == ports.len() { "" } else { "," }
        )
        .unwrap()
    }
    out.push_str(");\n\n");
    for n in &ports {
        writeln!(
            out,
            "    {} wire{} {};",
            if n.kind == GateKind::Input {
                "input"
            } else {
                "output"
            },
            range(n.width),
            net(n)
        )
        .unwrap()
    }
    for n in c
        .nodes
        .iter()
        .filter(|n| !matches!(n.kind, GateKind::Input | GateKind::Output))
    {
        let storage = if (n.kind.is_sequential() && !matches!(n.kind, GateKind::Ram))
            || n.kind == GateKind::Clock
        {
            "logic"
        } else {
            "wire"
        };
        writeln!(out, "    {storage}{} {};", range(n.width), net(n)).unwrap();
        if matches!(n.kind, GateKind::Rom | GateKind::Ram) {
            writeln!(
                out,
                "    logic{} {}_mem [0:{}];",
                range(n.width),
                net(n),
                (1usize << n.address_width.clamp(1, 16)) - 1
            )
            .unwrap();
        }
    }
    out.push('\n');
    for n in &c.nodes {
        let y = net(n);
        let a = input(c, n, 0);
        let b = input(c, n, 1);
        let d = input(c, n, 2);
        let e = input(c, n, 3);
        let delay = if n.delay_ps > 0 {
            format!(" #({})", n.delay_ps)
        } else {
            String::new()
        };
        match n.kind{
        GateKind::Input=>{},GateKind::Output=>{writeln!(out,"    assign {y} = {a};").unwrap()},GateKind::Const0=>{writeln!(out,"    assign {y} = '0;").unwrap()},GateKind::Const1=>{writeln!(out,"    assign {y} = '1;").unwrap()},GateKind::Constant=>{let literal=if n.source_text.starts_with("0b"){format!("{}'b{}",n.width,n.source_text[2..].replace('_',""))}else if n.source_text.starts_with("0x"){format!("{}'h{}",n.width,n.source_text[2..].replace('_',""))}else{format!("{}'d{}",n.width,n.source_text.replace('_',""))};writeln!(out,"    assign {y} = {literal};").unwrap()},
        GateKind::Clock=>{let half=n.clock_period_ms.max(2)*1_000_000_000/2;writeln!(out,"    initial {y} = 1'b0;\n    always #{half} {y} = ~{y};").unwrap()},
        GateKind::Buffer=>writeln!(out,"    buf{delay} ({y}, {a});").unwrap(),GateKind::Not=>writeln!(out,"    not{delay} ({y}, {a});").unwrap(),GateKind::And=>writeln!(out,"    and{delay} ({y}, {a}, {b});").unwrap(),GateKind::Nand=>writeln!(out,"    nand{delay} ({y}, {a}, {b});").unwrap(),GateKind::Or=>writeln!(out,"    or{delay} ({y}, {a}, {b});").unwrap(),GateKind::Nor=>writeln!(out,"    nor{delay} ({y}, {a}, {b});").unwrap(),GateKind::Xor=>writeln!(out,"    xor{delay} ({y}, {a}, {b});").unwrap(),GateKind::Xnor=>writeln!(out,"    xnor{delay} ({y}, {a}, {b});").unwrap(),
        GateKind::Equal=>writeln!(out,"    assign{delay} {y} = ({a} == {b});").unwrap(),GateKind::Majority=>writeln!(out,"    assign{delay} {y} = ({a} & {b}) | ({a} & {d}) | ({b} & {d});").unwrap(),GateKind::Mux2=>writeln!(out,"    assign{delay} {y} = {d} ? {b} : {a};").unwrap(),GateKind::BitSelect=>writeln!(out,"    assign{delay} {y} = {a}[{}];",n.bit_index).unwrap(),GateKind::BusSlice=>writeln!(out,"    assign{delay} {y} = {a}[{} +: {}];",n.bit_index,n.width).unwrap(),GateKind::BusConcat=>writeln!(out,"    assign{delay} {y} = {{{b}, {a}}};").unwrap(),
        GateKind::Rom|GateKind::Ram=>{let depth=1usize<<n.address_width.clamp(1,16);writeln!(out,"    initial begin for (integer i = 0; i < {depth}; i++) {y}_mem[i] = '0;").unwrap();for(index,word)in n.memory.iter().take(depth).enumerate(){writeln!(out,"        {y}_mem[{index}] = {}'b{};",n.width,word.vcd_bits()).unwrap()}out.push_str("    end\n");writeln!(out,"    assign{delay} {y} = {y}_mem[{a}];").unwrap();if n.kind==GateKind::Ram{writeln!(out,"    always_ff @(posedge {e}) if ({d}) {y}_mem[{a}] <= {b};").unwrap()}},
        GateKind::Dff=>writeln!(out,"    always_ff @(posedge {b}) {y} <= {a};").unwrap(),GateKind::Tff=>writeln!(out,"    always_ff @(posedge {b}) if ({a}) {y} <= ~{y};").unwrap(),GateKind::Jkff=>writeln!(out,"    always_ff @(posedge {d}) case ({{{a}, {b}}}) 2'b01: {y} <= '0; 2'b10: {y} <= '1; 2'b11: {y} <= ~{y}; default: {y} <= {y}; endcase").unwrap(),GateKind::SrLatch=>writeln!(out,"    always_latch begin if ({a} && !{b}) {y} <= '1; else if (!{a} && {b}) {y} <= '0; end").unwrap(),
    }
    }
    out.push_str("\nendmodule\n");
    out
}

fn xml(text: &str) -> String {
    text.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}
fn size(n: &Node) -> (f32, f32) {
    (
        if n.kind == GateKind::Input { 96. } else { 72. },
        (n.kind.inputs() as f32 * 20. + 10.).max(50.),
    )
}
pub fn svg(c: &Circuit) -> String {
    let (min_x, min_y, max_x, max_y) = if c.nodes.is_empty() {
        (0., 0., 800., 600.)
    } else {
        c.nodes.iter().fold(
            (f32::MAX, f32::MAX, f32::MIN, f32::MIN),
            |(lx, ly, hx, hy), n| {
                let (w, h) = size(n);
                (
                    lx.min(n.pos.x),
                    ly.min(n.pos.y),
                    hx.max(n.pos.x + w),
                    hy.max(n.pos.y + h),
                )
            },
        )
    };
    let margin = 60.;
    let ox = margin - min_x;
    let oy = margin - min_y;
    let width = max_x - min_x + margin * 2.;
    let height = max_y - min_y + margin * 2.;
    let mut out = format!(
        r##"<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}"><rect width="100%" height="100%" fill="#171a21"/><g font-family="Noto Sans CJK SC,Microsoft YaHei,sans-serif">"##
    );
    for w in &c.wires {
        if let (Some(a), Some(b)) = (
            c.nodes.iter().find(|n| n.id == w.from),
            c.nodes.iter().find(|n| n.id == w.to),
        ) {
            let (aw, ah) = size(a);
            let p1 = (a.pos.x + aw + ox, a.pos.y + ah / 2. + oy);
            let p2 = (b.pos.x + ox, b.pos.y + 15. + w.input as f32 * 20. + oy);
            let mid = (p1.0 + p2.0) / 2.;
            let color = if a.logic.as_bool() == Some(true) {
                "#ffe050"
            } else {
                "#718096"
            };
            let stroke = if a.width > 1 { 4 } else { 2 };
            writeln!(
                out,
                r##"<path d="M {} {} H {} V {} H {}" fill="none" stroke="{}" stroke-width="{}"/>"##,
                p1.0, p1.1, mid, p2.1, p2.0, color, stroke
            )
            .unwrap();
            if a.width > 1 {
                writeln!(
                    out,
                    r##"<text x="{}" y="{}" fill="#78beff" font-size="11">/{}</text>"##,
                    mid + 4.,
                    (p1.1 + p2.1) / 2.,
                    a.width
                )
                .unwrap();
            }
        }
    }
    for n in &c.nodes {
        let (w, h) = size(n);
        let x = n.pos.x + ox;
        let y = n.pos.y + oy;
        let border = match n.logic {
            crate::logic::Logic4::One => "#ffe050",
            crate::logic::Logic4::Zero => "#78beff",
            crate::logic::Logic4::X => "#ff5ab4",
            crate::logic::Logic4::Z => "#888888",
        };
        writeln!(out,r##"<g><rect x="{x}" y="{y}" width="{w}" height="{h}" rx="7" fill="#303744" stroke="{border}" stroke-width="2"/>"##).unwrap();
        let title = if n.label.is_empty() {
            n.kind.name()
        } else {
            &n.label
        };
        writeln!(out,r##"<text x="{}" y="{}" text-anchor="middle" fill="white" font-size="12"><tspan x="{}">{}</tspan><tspan x="{}" dy="16">#{} [{}]</tspan></text>"##,x+w/2.,y+h/2.-7.,x+w/2.,xml(title),x+w/2.,n.id,n.logic.symbol()).unwrap();
        for i in 0..n.kind.inputs() {
            let py = y + 15. + i as f32 * 20.;
            writeln!(out,r##"<circle cx="{x}" cy="{py}" r="5" fill="#ff964b"/><text x="{}" y="{}" text-anchor="end" dominant-baseline="middle" fill="#ffb96e" font-size="9">{}</text>"##,x-9.,py,n.kind.input_name(i)).unwrap()
        }
        writeln!(
            out,
            r##"<circle cx="{}" cy="{}" r="5" fill="#5ab4ff"/></g>"##,
            x + w,
            y + h / 2.
        )
        .unwrap();
    }
    out.push_str("</g></svg>\n");
    out
}

pub fn save_system_verilog(path: &Path, c: &Circuit) -> Result<(), String> {
    std::fs::write(path, system_verilog(c)).map_err(|e| format!("SystemVerilog 写入失败：{e}"))
}
pub fn save_svg(path: &Path, c: &Circuit) -> Result<(), String> {
    std::fs::write(path, svg(c)).map_err(|e| format!("SVG 写入失败：{e}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use egui::Pos2;
    #[test]
    fn exports_structural_system_verilog() {
        let mut c = Circuit::default();
        let a = c.add(GateKind::Input, Pos2::ZERO);
        let b = c.add(GateKind::Input, Pos2::ZERO);
        let y = c.add(GateKind::And, Pos2::ZERO);
        let o = c.add(GateKind::Output, Pos2::ZERO);
        c.connect(a, y, 0).unwrap();
        c.connect(b, y, 1).unwrap();
        c.connect(y, o, 0).unwrap();
        let sv = system_verilog(&c);
        assert!(sv.contains("module hifpga_top"));
        assert!(sv.contains("and (n_3, in_1, in_2);"));
        assert!(sv.contains("assign out_4 = n_3;"));
    }
    #[test]
    fn svg_contains_nodes_wires_and_bus_labels() {
        let mut c = Circuit::default();
        let a = c.add(GateKind::Input, Pos2::ZERO);
        let o = c.add(GateKind::Output, Pos2::new(200., 0.));
        c.nodes[0].width = 8;
        c.nodes[1].width = 8;
        c.connect(a, o, 0).unwrap();
        let image = svg(&c);
        assert!(image.starts_with("<svg"));
        assert!(image.contains("<path"));
        assert!(image.contains("/8"));
    }
    #[test]
    fn exports_ram_array_and_edge_triggered_write() {
        let mut c = Circuit::default();
        c.add(GateKind::Ram, Pos2::ZERO);
        let n = &mut c.nodes[0];
        n.width = 8;
        n.address_width = 4;
        n.memory
            .push(crate::logic::LogicBus::parse("0xA5", 8).unwrap());
        let sv = system_verilog(&c);
        assert!(sv.contains("logic [7:0] n_1_mem [0:15]"));
        assert!(sv.contains("n_1_mem[0] = 8'b10100101"));
        assert!(sv.contains("always_ff @(posedge"));
    }
}
