/*
 * QTest end-to-end test for the SM501/SM502 Command List interpreter.
 *
 * Copyright (c) 2026 Qiyou Wu <wuqiyou2002@126.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This exercises the real PCI/MMIO path (the host-only core unit test does
 * not cover the device wiring):
 *   1. write a CL program into local VRAM through BAR0,
 *   2. start it by writing 0x18 with S=1 (the MMIO write runs synchronously),
 *   3. read back 0x18 (PC/Idle), 0x1C (condition), 0x20 (GOSUB return
 *      address) and 0x24 (status baseline), and observe a VRAM side effect.
 *
 * The command word encoding mirrors hw/display/sm501_cl_core.h and the SM501
 * Databook printed pages 6-6..6-11.  The test is black-box: it only touches
 * PCI config space and the two MMIO BARs.
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "libqos/pci.h"
#include "libqos/pci-pc.h"

/* include/hw/pci/pci_ids.h */
#define SM501_VENDOR_ID              0x126fu
#define SM501_DEVICE_ID              0x0501u

/*
 * BAR1 is the mmio_region; system config sits at offset 0
 * (SM501_SYS_CONFIG).
 */
#define CL_REG_CONTROL              0x18u
#define CL_REG_CONDITION            0x1cu
#define CL_REG_RETURN_ADDR          0x20u
#define CL_REG_STATUS               0x24u

#define CL_CTRL_START               (1u << 31)
#define CL_CTRL_IDLE                (1u << 30)
#define CL_CTRL_PC_MASK             0x0ffffff8u

/* sm501_cl_port_hw_status() idle baseline after SM501_CL_STATUS_MASK. */
#define CL_STATUS_IDLE_BASELINE     0x00180002u

/* BAR0 is the local VRAM (local_mem_region). */
#define VRAM_PROG_BASE              0x0000u
#define VRAM_DATA_DST               0x2000u

/* Command opcodes (w0[31:28]), matching sm501_cl_core.h. */
#define CL_OP_LOAD_MEM              0x0u
#define CL_OP_FINISH                0x8u
#define CL_OP_GOSUB                 0xau
#define CL_OP_RETURN                0xbu

static void save_dev(QPCIDevice *dev, int devfn, void *data)
{
    QPCIDevice **out = data;

    *out = dev;
}

static QPCIDevice *sm501_find(QTestState *qts, QPCIBus **bus)
{
    QPCIDevice *dev = NULL;

    *bus = qpci_new_pc(qts, NULL);
    qpci_device_foreach(*bus, SM501_VENDOR_ID, SM501_DEVICE_ID,
                        save_dev, &dev);
    g_assert_nonnull(dev);
    qpci_device_enable(dev);
    return dev;
}

static uint32_t mmio_readl(QPCIDevice *dev, QPCIBar bar, uint64_t off)
{
    uint32_t val;

    qpci_memread(dev, bar, off, &val, sizeof(val));
    return val;
}

static void mmio_writel(QPCIDevice *dev, QPCIBar bar, uint64_t off,
                        uint32_t val)
{
    qpci_memwrite(dev, bar, off, &val, sizeof(val));
}

static uint32_t vram_read32(QPCIDevice *dev, QPCIBar bar, uint64_t off)
{
    uint32_t val;

    qpci_memread(dev, bar, off, &val, sizeof(val));
    return val;
}

/* Write 0x18 with S=1; the device runs the list to FINISH/WAIT/ERROR. */
static void cl_start(QPCIDevice *dev, QPCIBar mmio, uint32_t pc)
{
    mmio_writel(dev, mmio, CL_REG_CONTROL,
                (pc & CL_CTRL_PC_MASK) | CL_CTRL_START);
}

/*
 * A single FINISH at VRAM_PROG_BASE.  After FINISH the PC stays on the
 * FINISH word and Idle is reported; no GOSUB has run so 0x20 is zero and
 * 0x1C stays at its reset value.  0x24 reports the fixed idle baseline.
 */
static void test_finish_basic(void)
{
    QTestState *qts = qtest_init("-device sm501");
    QPCIBus *bus;
    QPCIDevice *dev = sm501_find(qts, &bus);
    QPCIBar vram = qpci_iomap(dev, 0, NULL);
    QPCIBar mmio = qpci_iomap(dev, 1, NULL);

    uint32_t prog[2] = {
        (CL_OP_FINISH << 28), 0x00000000u,
    };
    qpci_memwrite(dev, vram, VRAM_PROG_BASE, prog, sizeof(prog));

    cl_start(dev, mmio, VRAM_PROG_BASE);

    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_CONTROL),
                    ==, VRAM_PROG_BASE | CL_CTRL_IDLE);
    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_CONDITION), ==, 0);
    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_RETURN_ADDR), ==, 0);
    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_STATUS),
                    ==, CL_STATUS_IDLE_BASELINE);

    g_free(dev);
    qpci_free_pc(bus);
    qtest_quit(qts);
}

/*
 * GOSUB/RETURN layout (byte offsets):
 *   0x00 GOSUB 0x10 (absolute, R=0)
 *   0x08 FINISH
 *   0x10 RETURN
 * GOSUB stores pc+8 (0x08) in 0x20; RETURN resumes at 0x08 where FINISH
 * stops.  The final PC is 0x08 and 0x20 keeps the return address.
 */
static void test_gosub_return(void)
{
    QTestState *qts = qtest_init("-device sm501");
    QPCIBus *bus;
    QPCIDevice *dev = sm501_find(qts, &bus);
    QPCIBar vram = qpci_iomap(dev, 0, NULL);
    QPCIBar mmio = qpci_iomap(dev, 1, NULL);

    uint32_t prog[8] = { 0 };
    prog[0] = (CL_OP_GOSUB << 28) | 0x10u; /* 0x00: GOSUB 0x10 */
    prog[1] = 0x00000000u;                 /* 0x04: w1, R=0 absolute */
    prog[2] = (CL_OP_FINISH << 28);        /* 0x08: FINISH */
    prog[3] = 0x00000000u;
    prog[4] = (CL_OP_RETURN << 28);        /* 0x10: RETURN */
    prog[5] = 0x00000000u;
    qpci_memwrite(dev, vram, VRAM_PROG_BASE, prog, sizeof(prog));

    cl_start(dev, mmio, VRAM_PROG_BASE);

    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_RETURN_ADDR), ==, 0x08);
    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_CONTROL),
                    ==, 0x08u | CL_CTRL_IDLE);
    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_STATUS),
                    ==, CL_STATUS_IDLE_BASELINE);

    g_free(dev);
    qpci_free_pc(bus);
    qtest_quit(qts);
}

/*
 * LOAD_MEM (W=0, whole dword) writes an immediate to VRAM_DATA_DST, then
 * FINISH.  The CL writes through the same RAM that BAR0 exposes, so the
 * guest-visible VRAM word must change.  This also proves the program written
 * through BAR0 is the same memory the interpreter fetches from.
 */
static void test_load_mem_vram(void)
{
    QTestState *qts = qtest_init("-device sm501");
    QPCIBus *bus;
    QPCIDevice *dev = sm501_find(qts, &bus);
    QPCIBar vram = qpci_iomap(dev, 0, NULL);
    QPCIBar mmio = qpci_iomap(dev, 1, NULL);

    const uint32_t magic = 0xDEADBEEFu;
    uint32_t prog[4] = {
        /* 0x00: LOAD_MEM W=0, addr=0x2000 (w0[27:1], bit0 W=0) */
        (CL_OP_LOAD_MEM << 28) | (VRAM_DATA_DST & 0x0ffffffeu),
        magic,                          /* 0x04: w1 data */
        (CL_OP_FINISH << 28),           /* 0x08: FINISH */
        0x00000000u,
    };
    qpci_memwrite(dev, vram, VRAM_PROG_BASE, prog, sizeof(prog));

    cl_start(dev, mmio, VRAM_PROG_BASE);

    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_CONTROL),
                    ==, 0x08u | CL_CTRL_IDLE);
    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_RETURN_ADDR), ==, 0);
    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_STATUS),
                    ==, CL_STATUS_IDLE_BASELINE);
    g_assert_cmphex(vram_read32(dev, vram, VRAM_DATA_DST), ==, magic);

    g_free(dev);
    qpci_free_pc(bus);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/sm501-cl/finish-basic", test_finish_basic);
    qtest_add_func("/sm501-cl/gosub-return", test_gosub_return);
    qtest_add_func("/sm501-cl/load-mem-vram", test_load_mem_vram);
    return g_test_run();
}
