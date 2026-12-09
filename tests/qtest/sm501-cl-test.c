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
#include "migration/migration-qmp.h"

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

/*
 * Interrupt registers (Databook Ch.2): 0x28 raw status/clear, 0x2C masked
 * status, 0x30 mask; CI (Command Interpreter) is bit 0.
 */
#define REG_RAW_IRQ_STATUS          0x28u
#define REG_IRQ_STATUS              0x2cu
#define REG_IRQ_MASK                0x30u
#define IRQ_CI_BIT                  (1u << 0)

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
#define CL_OP_STATUS_TEST           0x6u
#define CL_OP_FINISH                0x8u
#define CL_OP_GOSUB                 0xau
#define CL_OP_RETURN                0xbu
#define CL_OP_COND_JMP              0xcu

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

/*
 * STATUS_TEST matches the fixed idle baseline 0x00180002, which has 2F
 * (bit 1) set.  mask=2F / expected=1 passes and the list reaches FINISH.
 */
static void test_status_test_pass(void)
{
    QTestState *qts = qtest_init("-device sm501");
    QPCIBus *bus;
    QPCIDevice *dev = sm501_find(qts, &bus);
    QPCIBar vram = qpci_iomap(dev, 0, NULL);
    QPCIBar mmio = qpci_iomap(dev, 1, NULL);

    uint32_t prog[4] = {
        (CL_OP_STATUS_TEST << 28) | (1u << 1), /* 0x00 mask=2F */
        (1u << 1),                             /* 0x04 expected 2F=1 */
        (CL_OP_FINISH << 28),                  /* 0x08 FINISH */
        0x00000000u,
    };
    qpci_memwrite(dev, vram, VRAM_PROG_BASE, prog, sizeof(prog));

    cl_start(dev, mmio, VRAM_PROG_BASE);

    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_CONTROL),
                    ==, 0x08u | CL_CTRL_IDLE);
    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_STATUS),
                    ==, CL_STATUS_IDLE_BASELINE);

    g_free(dev);
    qpci_free_pc(bus);
    qtest_quit(qts);
}

/*
 * mask=2S (bit 2) with expected=1 does not match the baseline (2S=0), so
 * STATUS_TEST blocks with PC held on the command and running still set.
 * Retrying at the same PC re-evaluates the fixed hw_status and blocks again.
 */
static void test_status_test_block(void)
{
    QTestState *qts = qtest_init("-device sm501");
    QPCIBus *bus;
    QPCIDevice *dev = sm501_find(qts, &bus);
    QPCIBar vram = qpci_iomap(dev, 0, NULL);
    QPCIBar mmio = qpci_iomap(dev, 1, NULL);

    uint32_t prog[4] = {
        (CL_OP_STATUS_TEST << 28) | (1u << 2), /* 0x00 mask=2S */
        (1u << 2),                             /* 0x04 expected 2S=1 */
        (CL_OP_FINISH << 28),                  /* 0x08 must not be reached */
        0x00000000u,
    };
    qpci_memwrite(dev, vram, VRAM_PROG_BASE, prog, sizeof(prog));

    cl_start(dev, mmio, VRAM_PROG_BASE);

    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_CONTROL),
                    ==, VRAM_PROG_BASE | CL_CTRL_START);
    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_STATUS),
                    ==, CL_STATUS_IDLE_BASELINE);

    cl_start(dev, mmio, VRAM_PROG_BASE);
    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_CONTROL),
                    ==, VRAM_PROG_BASE | CL_CTRL_START);

    g_free(dev);
    qpci_free_pc(bus);
    qtest_quit(qts);
}

/*
 * COND_JMP is always relative: target = pc + 8 + sign28(w0[27:1]).
 * The program at 0x00 jumps to 0x18 (offset +0x10) when
 * (w1 mask & 0x1C condition) != 0; otherwise it falls through to the
 * FINISH at 0x08.  The condition register is preset through MMIO 0x1C.
 */
static void cond_jmp_case(uint32_t cond, uint32_t expect_pc)
{
    QTestState *qts = qtest_init("-device sm501");
    QPCIBus *bus;
    QPCIDevice *dev = sm501_find(qts, &bus);
    QPCIBar vram = qpci_iomap(dev, 0, NULL);
    QPCIBar mmio = qpci_iomap(dev, 1, NULL);

    uint32_t prog[8] = {
        (CL_OP_COND_JMP << 28) | 0x10u, 0x00000001u, /* 0x00 -> 0x18 */
        (CL_OP_FINISH << 28), 0x00000000u,            /* 0x08 fall-through */
        0x00000000u, 0x00000000u,                     /* 0x10 pad */
        (CL_OP_FINISH << 28), 0x00000000u,             /* 0x18 taken target */
    };
    qpci_memwrite(dev, vram, VRAM_PROG_BASE, prog, sizeof(prog));

    mmio_writel(dev, mmio, CL_REG_CONDITION, cond);
    cl_start(dev, mmio, VRAM_PROG_BASE);

    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_CONTROL),
                    ==, expect_pc | CL_CTRL_IDLE);
    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_RETURN_ADDR), ==, 0);
    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_STATUS),
                    ==, CL_STATUS_IDLE_BASELINE);

    g_free(dev);
    qpci_free_pc(bus);
    qtest_quit(qts);
}

static void test_cond_jmp_taken(void)
{
    cond_jmp_case(0x1u, 0x18u);
}

static void test_cond_jmp_not_taken(void)
{
    cond_jmp_case(0x0u, 0x08u);
}

/*
 * Program a single FINISH with I=1 at VRAM_PROG_BASE and start it.  This
 * latches the CI interrupt (raw 0x28 bit 0) in the device.
 */
static void cl_finish_irq_run(QPCIDevice *dev, QPCIBar vram, QPCIBar mmio)
{
    uint32_t prog[2] = {
        (CL_OP_FINISH << 28) | 0x1u, /* I=1: generate the CI interrupt */
        0x00000000u,
    };
    qpci_memwrite(dev, vram, VRAM_PROG_BASE, prog, sizeof(prog));
    cl_start(dev, mmio, VRAM_PROG_BASE);
}

/*
 * FINISH I=1 latches CI in the raw register 0x28 and, when 0x30 bit 0 is
 * enabled, in the masked status 0x2C.  0x28 is write-1-to-clear (a write
 * of 0 has no effect); changing the mask re-evaluates 0x2C without rerunning.
 */
static void test_irq_ci_latch_mask_clear(void)
{
    QTestState *qts = qtest_init("-device sm501");
    QPCIBus *bus;
    QPCIDevice *dev = sm501_find(qts, &bus);
    QPCIBar vram = qpci_iomap(dev, 0, NULL);
    QPCIBar mmio = qpci_iomap(dev, 1, NULL);

    /* Reset defaults: no raw latch and no mask. */
    g_assert_cmphex(mmio_readl(dev, mmio, REG_RAW_IRQ_STATUS), ==, 0);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_IRQ_STATUS), ==, 0);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_IRQ_MASK), ==, 0);

    /* Enable CI in the mask, then finish with I=1. */
    mmio_writel(dev, mmio, REG_IRQ_MASK, IRQ_CI_BIT);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_IRQ_MASK), ==, IRQ_CI_BIT);

    cl_finish_irq_run(dev, vram, mmio);

    g_assert_cmphex(mmio_readl(dev, mmio, CL_REG_CONTROL),
                    ==, VRAM_PROG_BASE | CL_CTRL_IDLE);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_RAW_IRQ_STATUS),
                    ==, IRQ_CI_BIT);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_IRQ_STATUS),
                    ==, IRQ_CI_BIT);

    /* Writing 0 to the W1C register must not clear the latch. */
    mmio_writel(dev, mmio, REG_RAW_IRQ_STATUS, 0);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_RAW_IRQ_STATUS),
                    ==, IRQ_CI_BIT);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_IRQ_STATUS),
                    ==, IRQ_CI_BIT);

    /* Masking hides the masked status but leaves the raw latch set. */
    mmio_writel(dev, mmio, REG_IRQ_MASK, 0);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_IRQ_STATUS), ==, 0);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_RAW_IRQ_STATUS),
                    ==, IRQ_CI_BIT);

    /* Re-enabling the mask re-asserts masked status without rerunning. */
    mmio_writel(dev, mmio, REG_IRQ_MASK, IRQ_CI_BIT);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_IRQ_STATUS),
                    ==, IRQ_CI_BIT);

    /* W1C clear removes both raw and masked status. */
    mmio_writel(dev, mmio, REG_RAW_IRQ_STATUS, IRQ_CI_BIT);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_RAW_IRQ_STATUS), ==, 0);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_IRQ_STATUS), ==, 0);

    /* With the latch gone, enabling the mask does not raise the line. */
    mmio_writel(dev, mmio, REG_IRQ_MASK, IRQ_CI_BIT);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_IRQ_STATUS), ==, 0);

    g_free(dev);
    qpci_free_pc(bus);
    qtest_quit(qts);
}

/*
 * With the reset-default mask (CI disabled), FINISH I=1 still latches the
 * raw status 0x28 but 0x2C stays clear; enabling the mask afterwards makes
 * 0x2C report CI without re-executing the list.
 */
static void test_irq_ci_masked_by_default(void)
{
    QTestState *qts = qtest_init("-device sm501");
    QPCIBus *bus;
    QPCIDevice *dev = sm501_find(qts, &bus);
    QPCIBar vram = qpci_iomap(dev, 0, NULL);
    QPCIBar mmio = qpci_iomap(dev, 1, NULL);

    cl_finish_irq_run(dev, vram, mmio);

    g_assert_cmphex(mmio_readl(dev, mmio, REG_RAW_IRQ_STATUS),
                    ==, IRQ_CI_BIT);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_IRQ_STATUS), ==, 0);

    mmio_writel(dev, mmio, REG_IRQ_MASK, IRQ_CI_BIT);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_IRQ_STATUS),
                    ==, IRQ_CI_BIT);

    mmio_writel(dev, mmio, REG_RAW_IRQ_STATUS, IRQ_CI_BIT);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_RAW_IRQ_STATUS), ==, 0);
    g_assert_cmphex(mmio_readl(dev, mmio, REG_IRQ_STATUS), ==, 0);

    g_free(dev);
    qpci_free_pc(bus);
    qtest_quit(qts);
}

/*
 * Live migration of the CL/IRQ state between two qtest instances.  The
 * source finishes a list with I=1 while CI is enabled in the mask, so the
 * raw latch (0x28), masked status (0x2C), mask (0x30), PC (0x18) and
 * condition (0x1C) are all non-trivial.  The destination must report the
 * same values after migration, exercising the v2 VMState (cl struct plus
 * raw_irq_status) and the post_load IRQ re-drive.
 */
static void test_cl_migration(void)
{
    g_autofree char *sock_path =
        g_strdup_printf("%s/sm501-cl-mig-%u.sock",
                        g_get_tmp_dir(), g_random_int());
    g_autofree char *uri = g_strdup_printf("unix:%s", sock_path);
    QTestState *src = qtest_init("-device sm501");
    QTestState *dst = qtest_init("-device sm501 -incoming defer");
    QPCIBus *src_bus, *dst_bus;
    QPCIDevice *src_dev, *dst_dev;
    QPCIBar src_vram, src_mmio, dst_vram, dst_mmio;

    src_dev = sm501_find(src, &src_bus);
    src_vram = qpci_iomap(src_dev, 0, NULL);
    src_mmio = qpci_iomap(src_dev, 1, NULL);

    /* Non-trivial condition, CI enabled, then FINISH I=1. */
    mmio_writel(src_dev, src_mmio, CL_REG_CONDITION, 0x12345678u);
    mmio_writel(src_dev, src_mmio, REG_IRQ_MASK, IRQ_CI_BIT);
    cl_finish_irq_run(src_dev, src_vram, src_mmio);

    g_assert_cmphex(mmio_readl(src_dev, src_mmio, REG_RAW_IRQ_STATUS),
                    ==, IRQ_CI_BIT);
    g_assert_cmphex(mmio_readl(src_dev, src_mmio, REG_IRQ_STATUS),
                    ==, IRQ_CI_BIT);

    migrate_set_capability(src, "events", true);
    migrate_incoming_qmp(dst, uri, NULL, "{}");
    migrate_qmp(src, NULL, uri, NULL, "{}");
    wait_for_migration_complete(src);

    /* Touch the destination only after the migration completes. */
    dst_dev = sm501_find(dst, &dst_bus);
    dst_vram = qpci_iomap(dst_dev, 0, NULL);
    dst_mmio = qpci_iomap(dst_dev, 1, NULL);

    g_assert_cmphex(mmio_readl(dst_dev, dst_mmio, CL_REG_CONDITION),
                    ==, 0x12345678u);
    g_assert_cmphex(mmio_readl(dst_dev, dst_mmio, REG_IRQ_MASK),
                    ==, IRQ_CI_BIT);
    g_assert_cmphex(mmio_readl(dst_dev, dst_mmio, REG_RAW_IRQ_STATUS),
                    ==, IRQ_CI_BIT);
    g_assert_cmphex(mmio_readl(dst_dev, dst_mmio, REG_IRQ_STATUS),
                    ==, IRQ_CI_BIT);
    g_assert_cmphex(mmio_readl(dst_dev, dst_mmio, CL_REG_CONTROL),
                    ==, VRAM_PROG_BASE | CL_CTRL_IDLE);
    g_assert_cmphex(vram_read32(dst_dev, dst_vram, VRAM_PROG_BASE),
                    ==, (CL_OP_FINISH << 28) | 0x1u);

    qpci_free_pc(dst_bus);
    qpci_free_pc(src_bus);
    g_free(dst_dev);
    g_free(src_dev);
    qtest_quit(dst);
    qtest_quit(src);
    g_unlink(sock_path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/sm501-cl/finish-basic", test_finish_basic);
    qtest_add_func("/sm501-cl/gosub-return", test_gosub_return);
    qtest_add_func("/sm501-cl/load-mem-vram", test_load_mem_vram);
    qtest_add_func("/sm501-cl/status-test-pass", test_status_test_pass);
    qtest_add_func("/sm501-cl/status-test-block", test_status_test_block);
    qtest_add_func("/sm501-cl/cond-jmp-taken", test_cond_jmp_taken);
    qtest_add_func("/sm501-cl/cond-jmp-not-taken", test_cond_jmp_not_taken);
    qtest_add_func("/sm501-cl/irq-ci-latch-mask-clear",
                   test_irq_ci_latch_mask_clear);
    qtest_add_func("/sm501-cl/irq-ci-masked-by-default",
                   test_irq_ci_masked_by_default);
    qtest_add_func("/sm501-cl/migration-cl-state", test_cl_migration);
    return g_test_run();
}
