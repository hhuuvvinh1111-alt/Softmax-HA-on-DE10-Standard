// ============================================================================
// Copyright (c) 2026 
// Module: soc_top
// Description: Top-level module for Softmax SoC on DE10-Standard (Cyclone V SoC)
// ============================================================================

module soc_top (
    // ------------------------------------------------------------------------
    // Clock & Button (FPGA side)
    // ------------------------------------------------------------------------
    input         CLOCK_50,
    input  [0:0]  KEY,          // KEY[0]: Active-low manual reset button
    output [9:0]  LEDR,         // LEDR[0]: Heartbeat LED

    // ------------------------------------------------------------------------
    // HPS DDR3 SDRAM (Hard Memory Controller Pins)
    // ------------------------------------------------------------------------
    output [14:0] HPS_DDR3_ADDR,
    output [2:0]  HPS_DDR3_BA,
    output        HPS_DDR3_CK_P,
    output        HPS_DDR3_CK_N,
    output        HPS_DDR3_CKE,
    output        HPS_DDR3_CS_N,
    output        HPS_DDR3_RAS_N,
    output        HPS_DDR3_CAS_N,
    output        HPS_DDR3_WE_N,
    output        HPS_DDR3_RESET_N,
    inout  [31:0] HPS_DDR3_DQ,
    inout  [3:0]  HPS_DDR3_DQS_P,
    inout  [3:0]  HPS_DDR3_DQS_N,
    output        HPS_DDR3_ODT,
    output [3:0]  HPS_DDR3_DM,
    input         HPS_DDR3_RZQ,

    // ------------------------------------------------------------------------
    // HPS Dedicated I/O Peripherals (Ethernet, SD Card, USB, UART, QSPI, I2C, SPI)
    // ------------------------------------------------------------------------
    // Ethernet
    output        HPS_ENET_GTX_CLK,
    output [3:0]  HPS_ENET_TX_DATA,
    output        HPS_ENET_TX_EN,
    input         HPS_ENET_RX_CLK,
    input  [3:0]  HPS_ENET_RX_DATA,
    input         HPS_ENET_RX_DV,
    output        HPS_ENET_MDC,
    inout         HPS_ENET_MDIO,

    // SD Card
    output        HPS_SD_CLK,
    inout         HPS_SD_CMD,
    inout  [3:0]  HPS_SD_DATA,

    // USB OTG
    input         HPS_USB_CLKOUT,
    inout  [7:0]  HPS_USB_DATA,
    input         HPS_USB_DIR,
    input         HPS_USB_NXT,
    output        HPS_USB_STP,

    // UART (Console)
    input         HPS_UART_RX,
    output        HPS_UART_TX,

    // QSPI Flash
    output        HPS_FLASH_DCLK,
    output        HPS_FLASH_NCSO,
    inout  [3:0]  HPS_FLASH_DATA,

    // I2C (HPS I2C1, I2C2)
    inout         HPS_I2C1_SCLK,
    inout         HPS_I2C1_SDAT,
    inout         HPS_I2C2_SCLK,
    inout         HPS_I2C2_SDAT,

    // SPI (SPI0: LCDM, SPI1: General)
    output        HPS_LCM_SPIM_CLK,
    output        HPS_LCM_SPIM_MOSI,
    input         HPS_LCM_SPIM_MISO,
    output        HPS_LCM_SPIM_SS,
    output        HPS_SPIM_CLK,
    output        HPS_SPIM_MOSI,
    input         HPS_SPIM_MISO,
    inout         HPS_SPIM_SS
);

    // ========================================================================
    // Reset Logic: Gộp tín hiệu reset từ ARM HPS và nút bấm KEY[0]
    // ========================================================================
    wire hps_fpga_reset_n;
    wire combined_system_reset_n;

    // KEY[0] nhấn = 0 (Active-Low), hps_fpga_reset_n = 0 (Active-Low)
    // Dùng cổng AND: 1 trong 2 kích hoạt thì toàn bộ FPGA reset
    assign combined_system_reset_n = KEY[0] & hps_fpga_reset_n;

    // ========================================================================
    // Heartbeat LED (LEDR[0] nhấp nháy 1Hz để báo clock 50MHz đang chạy tốt)
    // ========================================================================
    reg [24:0] blink_cnt;
    always @(posedge CLOCK_50 or negedge combined_system_reset_n) begin
        if (!combined_system_reset_n)
            blink_cnt <= 25'd0;
        else
            blink_cnt <= blink_cnt + 1'b1;
    end
    assign LEDR[0]   = blink_cnt[24]; // Chớp tắt ~1.5 Hz
    assign LEDR[9:1] = 9'd0;

    // ========================================================================
    // Khởi tạo SoC Qsys System (soc_softmax)
    // ========================================================================
    soc_softmax u0 (
        // Clock & Reset
        .clk_clk                         (CLOCK_50),
        .reset_reset_n                   (combined_system_reset_n),
        .hps_0_h2f_reset_reset_n         (hps_fpga_reset_n),

        // HPS DDR3 Memory
        .memory_mem_a                    (HPS_DDR3_ADDR),
        .memory_mem_ba                   (HPS_DDR3_BA),
        .memory_mem_ck                   (HPS_DDR3_CK_P),
        .memory_mem_ck_n                 (HPS_DDR3_CK_N),
        .memory_mem_cke                  (HPS_DDR3_CKE),
        .memory_mem_cs_n                 (HPS_DDR3_CS_N),
        .memory_mem_ras_n                (HPS_DDR3_RAS_N),
        .memory_mem_cas_n                (HPS_DDR3_CAS_N),
        .memory_mem_we_n                 (HPS_DDR3_WE_N),
        .memory_mem_reset_n              (HPS_DDR3_RESET_N),
        .memory_mem_dq                   (HPS_DDR3_DQ),
        .memory_mem_dqs                  (HPS_DDR3_DQS_P),
        .memory_mem_dqs_n                (HPS_DDR3_DQS_N),
        .memory_mem_odt                  (HPS_DDR3_ODT),
        .memory_mem_dm                   (HPS_DDR3_DM),
        .memory_oct_rzqin                (HPS_DDR3_RZQ),

        // Ethernet (EMAC1)
        .hps_io_hps_io_emac1_inst_TX_CLK (HPS_ENET_GTX_CLK),
        .hps_io_hps_io_emac1_inst_TXD0   (HPS_ENET_TX_DATA[0]),
        .hps_io_hps_io_emac1_inst_TXD1   (HPS_ENET_TX_DATA[1]),
        .hps_io_hps_io_emac1_inst_TXD2   (HPS_ENET_TX_DATA[2]),
        .hps_io_hps_io_emac1_inst_TXD3   (HPS_ENET_TX_DATA[3]),
        .hps_io_hps_io_emac1_inst_RXD0   (HPS_ENET_RX_DATA[0]),
        .hps_io_hps_io_emac1_inst_RXD1   (HPS_ENET_RX_DATA[1]),
        .hps_io_hps_io_emac1_inst_RXD2   (HPS_ENET_RX_DATA[2]),
        .hps_io_hps_io_emac1_inst_RXD3   (HPS_ENET_RX_DATA[3]),
        .hps_io_hps_io_emac1_inst_MDIO   (HPS_ENET_MDIO),
        .hps_io_hps_io_emac1_inst_MDC    (HPS_ENET_MDC),
        .hps_io_hps_io_emac1_inst_RX_CTL (HPS_ENET_RX_DV),
        .hps_io_hps_io_emac1_inst_TX_CTL (HPS_ENET_TX_EN),
        .hps_io_hps_io_emac1_inst_RX_CLK (HPS_ENET_RX_CLK),

        // QSPI Flash
        .hps_io_hps_io_qspi_inst_IO0     (HPS_FLASH_DATA[0]),
        .hps_io_hps_io_qspi_inst_IO1     (HPS_FLASH_DATA[1]),
        .hps_io_hps_io_qspi_inst_IO2     (HPS_FLASH_DATA[2]),
        .hps_io_hps_io_qspi_inst_IO3     (HPS_FLASH_DATA[3]),
        .hps_io_hps_io_qspi_inst_SS0     (HPS_FLASH_NCSO),
        .hps_io_hps_io_qspi_inst_CLK     (HPS_FLASH_DCLK),

        // SD Card
        .hps_io_hps_io_sdio_inst_CMD     (HPS_SD_CMD),
        .hps_io_hps_io_sdio_inst_D0      (HPS_SD_DATA[0]),
        .hps_io_hps_io_sdio_inst_D1      (HPS_SD_DATA[1]),
        .hps_io_hps_io_sdio_inst_D2      (HPS_SD_DATA[2]),
        .hps_io_hps_io_sdio_inst_D3      (HPS_SD_DATA[3]),
        .hps_io_hps_io_sdio_inst_CLK     (HPS_SD_CLK),

        // USB OTG
        .hps_io_hps_io_usb1_inst_D0      (HPS_USB_DATA[0]),
        .hps_io_hps_io_usb1_inst_D1      (HPS_USB_DATA[1]),
        .hps_io_hps_io_usb1_inst_D2      (HPS_USB_DATA[2]),
        .hps_io_hps_io_usb1_inst_D3      (HPS_USB_DATA[3]),
        .hps_io_hps_io_usb1_inst_D4      (HPS_USB_DATA[4]),
        .hps_io_hps_io_usb1_inst_D5      (HPS_USB_DATA[5]),
        .hps_io_hps_io_usb1_inst_D6      (HPS_USB_DATA[6]),
        .hps_io_hps_io_usb1_inst_D7      (HPS_USB_DATA[7]),
        .hps_io_hps_io_usb1_inst_CLK     (HPS_USB_CLKOUT),
        .hps_io_hps_io_usb1_inst_STP     (HPS_USB_STP),
        .hps_io_hps_io_usb1_inst_DIR     (HPS_USB_DIR),
        .hps_io_hps_io_usb1_inst_NXT     (HPS_USB_NXT),

        // UART Console
        .hps_io_hps_io_uart0_inst_RX     (HPS_UART_RX),
        .hps_io_hps_io_uart0_inst_TX     (HPS_UART_TX),

        // I2C
        .hps_io_hps_io_i2c0_inst_SDA     (HPS_I2C1_SDAT),
        .hps_io_hps_io_i2c0_inst_SCL     (HPS_I2C1_SCLK),
        .hps_io_hps_io_i2c1_inst_SDA     (HPS_I2C2_SDAT),
        .hps_io_hps_io_i2c1_inst_SCL     (HPS_I2C2_SCLK),

        // SPI
        .hps_io_hps_io_spim0_inst_CLK    (HPS_LCM_SPIM_CLK),
        .hps_io_hps_io_spim0_inst_MOSI   (HPS_LCM_SPIM_MOSI),
        .hps_io_hps_io_spim0_inst_MISO   (HPS_LCM_SPIM_MISO),
        .hps_io_hps_io_spim0_inst_SS0    (HPS_LCM_SPIM_SS),
        .hps_io_hps_io_spim1_inst_CLK    (HPS_SPIM_CLK),
        .hps_io_hps_io_spim1_inst_MOSI   (HPS_SPIM_MOSI),
        .hps_io_hps_io_spim1_inst_MISO   (HPS_SPIM_MISO),
        .hps_io_hps_io_spim1_inst_SS0    (HPS_SPIM_SS)
    );

endmodule
