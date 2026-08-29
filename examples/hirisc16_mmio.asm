; HiRISC-16 MMIO 示例
; 0xE0: GPIO 数据，0xE1: GPIO 方向
; 0xF0～0xFF: 16 字符显示器
.org 0
    LDI R1, 72
    ST R1, 0xF0        ; H
    LDI R1, 105
    ST R1, 0xF1        ; i

    LDI R1, -1
    ST R1, 0xE1        ; GPIO 全部设为输出
    LDI R1, 0b01010101
    ST R1, 0xE0        ; 点亮交替 LED
    HALT
