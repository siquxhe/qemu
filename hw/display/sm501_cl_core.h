/*
 * SM501/SM502 Command List Interpreter - bit-exact core (decode + execute)
 *
 * Copyright (c) 2026 siquxhe
 *
 * SPDX-License-Identifier: MIT
 *
 * Bit fields are derived from the SM501 MSOC Databook B-1, printed pages
 * 6-6..6-11 (PDF 0-based index 183..188), cross-checked with the Python
 * toolchain in cl_toolchain/ (cl_disasm.py / cl_asm.py). This header is
 * intentionally dependency-free (standard C only) so the same decode/execute
 * core can be unit-tested on the host with gcc and compiled into QEMU.
 *
 * Known manual ambiguities (do not silently "fix" by guessing):
 *  - Load Memory: the bit-field diagram places Memory Address at w0[27:1]
 *    with W at w0[0], while the prose says Address Bits[3:0] are hardwired
 *    to 0 (128-bit aligned). We decode/execute the physical diagram field
 *    w0[27:1] (bit0 is W) and keep the aligned address w0[27:4] available
 *    to callers. Silicon behaviour is unverified.
 *  - W=1 byte enables B2=w1[31], B1=w1[30] are documented as active-high
 *    byte-enable signals for the 16-bit Word, but the manual does not state
 *    which of B1/B2 selects the low/high byte. The mapping below (B1->low
 *    byte at addr+0, B2->high byte at addr+1, little-endian) is an inference.
 *    When both enables are zero we write the whole 16-bit word, matching the
 *    default encoding produced by the assembler and the main prose.
 *  - Command-list memory endianness is not declared by the manual; the core
 *    treats each dword as little-endian (PCI convention). The port is
 *    responsible for byte<->dword assembly.
 */

#ifndef HW_DISPLAY_SM501_CL_CORE_H
#define HW_DISPLAY_SM501_CL_CORE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

/* ------------------------------------------------------------------ */
/* Register addresses (Databook Ch.6 Table 6-1 + Ch.2 Fig.2-3)        */
/* ------------------------------------------------------------------ */
#define SM501_CL_REG_CONTROL      0x18u /* Address/Control: S, Idle, PC */
#define SM501_CL_REG_CONDITION    0x1Cu /* Condition register, SW-defined */
#define SM501_CL_REG_RETURN_ADDR  0x20u /* Return Address (RO) */
#define SM501_CL_REG_STATUS       0x24u /* Command List Status (RO) */

/* 0x18 control bits */
#define SM501_CL_CTRL_START       (1u << 31) /* S: start */
#define SM501_CL_CTRL_IDLE        (1u << 30) /* Idle status */
#define SM501_CL_CTRL_PC_MASK     0x0FFFFFF8u /* PC[27:0], low 3 bits zero */

/* ------------------------------------------------------------------ */
/* Opcodes (w0[31:28])                                                */
/* ------------------------------------------------------------------ */
enum {
    SM501_CL_OP_LOAD_MEM        = 0x0,
    SM501_CL_OP_LOAD_REG        = 0x1,
    SM501_CL_OP_LOAD_MEM_IMM    = 0x2,
    SM501_CL_OP_LOAD_REG_IMM    = 0x3,
    SM501_CL_OP_LOAD_MEM_INDIR  = 0x4,
    SM501_CL_OP_LOAD_REG_INDIR  = 0x5,
    SM501_CL_OP_STATUS_TEST     = 0x6,
    /* 0x7 reserved */
    SM501_CL_OP_FINISH          = 0x8,
    SM501_CL_OP_GOTO            = 0x9,
    SM501_CL_OP_GOSUB           = 0xA,
    SM501_CL_OP_RETURN          = 0xB,
    SM501_CL_OP_COND_JMP        = 0xC,
    /* 0xD..0xF reserved */
};

/*
 * STATUS_TEST mask bits live in w0 and expected values in w1 at the same
 * relative bit positions. High group 2M..SP = bits 20..11 (contiguous),
 * low group 2S/2F/2E = bits 2/1/0. Bit 21, bits 10:4 and bit 3 are reserved.
 */
#define SM501_CL_STATUS_MASK       (((0x3FFu) << 11) | 0x7u) /* 0x1FF807 */

enum {
    SM501_CL_ST_2M = 20,
    SM501_CL_ST_CF = 19,
    SM501_CL_ST_2C = 18,
    SM501_CL_ST_DM = 17,
    SM501_CL_ST_CS = 16,
    SM501_CL_ST_VF = 15,
    SM501_CL_ST_VS = 14,
    SM501_CL_ST_PS = 13,
    SM501_CL_ST_SC = 12,
    SM501_CL_ST_SP = 11,
    SM501_CL_ST_2S = 2,
    SM501_CL_ST_2F = 1,
    SM501_CL_ST_2E = 0,
};

/* ------------------------------------------------------------------ */
/* Execution result                                                   */
/* ------------------------------------------------------------------ */
typedef enum {
    SM501_CL_RUN_OK = 0,       /* one command completed, continue */
    SM501_CL_RUN_FINISHED,     /* FINISH reached */
    SM501_CL_RUN_WAIT,         /* STATUS_TEST condition not met (PC held) */
    SM501_CL_RUN_ERROR,        /* reserved opcode / bad state / step limit */
} Sm501ClResult;

#define SM501_CL_DEFAULT_MAX_STEPS 1000000u

/*
 * Port interface. The core never touches QEMU state directly; the device
 * layer implements these callbacks. All addresses are byte addresses and
 * all accesses are 32-bit dwords (the port assembles bytes for the
 * command-list memory).
 */
typedef struct Sm501ClPort {
    uint32_t (*read_mem)(void *opaque, uint32_t addr);
    void     (*write_mem)(void *opaque, uint32_t addr, uint32_t val);
    uint32_t (*read_reg)(void *opaque, uint32_t addr);
    void     (*write_reg)(void *opaque, uint32_t addr, uint32_t val);
    uint32_t (*hw_status)(void *opaque);
    void    *opaque;
} Sm501ClPort;

/*
 * Decoded instruction. Fields are filled by sm501_cl_decode(); unused fields
 * are zero. This is the same structured view the Python decoder exposes.
 */
typedef struct Sm501ClIns {
    uint8_t  op;
    uint32_t w[4];
    uint32_t pc;
    uint32_t nwords;       /* dwords consumed (IMM includes dummy pad) */

    uint32_t addr;         /* primary address field (masked) */
    uint32_t addr2;        /* secondary address (INDIRECT source) */
    uint32_t data;         /* LOAD_MEM/REG data, or 16-bit Word */
    uint32_t count;        /* IMM / INDIRECT count */
    uint32_t src;          /* INDIRECT source address */
    uint32_t dst;          /* INDIRECT destination address */
    uint32_t mask;         /* STATUS_TEST mask (w0) */
    uint32_t values;       /* STATUS_TEST expected values (w1) */
    uint32_t condmask;     /* COND_JMP mask (w1) */
    uint32_t target;       /* resolved absolute jump target */
    int32_t  offset;       /* sign-extended 28-bit relative offset */

    uint8_t  W;
    uint8_t  I;
    uint8_t  R;
    uint8_t  b2;
    uint8_t  b1;
    uint8_t  is_relative;
    uint8_t  is_imm;
} Sm501ClIns;

/* Runtime core state (embedded in SM501State by the QEMU layer). */
typedef struct Sm501ClCore {
    uint32_t pc;           /* current command byte address */
    uint32_t ret_addr;     /* 0x20 GOSUB return address */
    uint32_t cond;         /* 0x1C software-defined condition register */
    bool     running;      /* true after Start until FINISH/error */
    bool     finish_irq;   /* FINISH I=1 pending interrupt (device wires IRQ) */
    uint32_t steps;        /* commands executed in current run */
    uint32_t max_steps;    /* guard against runaway loops; 0 = default */
    Sm501ClResult last_result;
    uint32_t error_pc;
    uint32_t error_code;   /* opcode, or 0xFFFF for step limit */
} Sm501ClCore;

/* ------------------------------------------------------------------ */
/* Helpers                                                            */
/* ------------------------------------------------------------------ */

/* Sign-extend a 28-bit field (bit27 is the sign bit). */
static inline int32_t sm501_cl_sign28(uint32_t x)
{
    x &= 0x0FFFFFFFu;
    if (x & 0x08000000u) {
        return (int32_t)(x - (1u << 28));
    }
    return (int32_t)x;
}

/* Number of dwords a command occupies, given its first two dwords. */
static inline uint32_t sm501_cl_length_dwords(uint32_t w0, uint32_t w1)
{
    uint8_t op = (uint8_t)((w0 >> 28) & 0xFu);

    switch (op) {
    case SM501_CL_OP_LOAD_MEM_IMM:
    case SM501_CL_OP_LOAD_REG_IMM: {
        uint32_t cnt = w1;
        return 2u + cnt + (cnt & 1u);
    }
    case SM501_CL_OP_LOAD_MEM_INDIR:
    case SM501_CL_OP_LOAD_REG_INDIR:
        return 4u;
    default:
        return 2u;
    }
}

/* ------------------------------------------------------------------ */
/* Decode                                                             */
/* ------------------------------------------------------------------ */

static inline void sm501_cl_decode(const uint32_t *w, uint32_t pc,
                                  Sm501ClIns *out)
{
    uint32_t w0, w1;

    memset(out, 0, sizeof(*out));
    out->pc = pc;
    if (w) {
        out->w[0] = w[0];
        out->w[1] = w[1];
        out->w[2] = w[2];
        out->w[3] = w[3];
    }
    w0 = out->w[0];
    w1 = out->w[1];
    out->op = (uint8_t)((w0 >> 28) & 0xFu);
    out->nwords = 2;

    switch (out->op) {
    case SM501_CL_OP_LOAD_MEM:
        out->W = (uint8_t)(w0 & 1u);
        out->addr = w0 & 0x0FFFFFFEu; /* diagram field [27:1], bit0 = W */
        if (out->W == 0) {
            out->data = w1;
        } else {
            out->b2 = (uint8_t)((w1 >> 31) & 1u);
            out->b1 = (uint8_t)((w1 >> 30) & 1u);
            out->data = w1 & 0xFFFFu;  /* 16-bit Word */
        }
        break;

    case SM501_CL_OP_LOAD_REG:
        out->addr = w0 & 0x0FFFFFFCu; /* RegAddr[27:2] */
        out->data = w1;
        break;

    case SM501_CL_OP_LOAD_MEM_IMM:
    case SM501_CL_OP_LOAD_REG_IMM:
        out->addr = w0 & 0x0FFFFFFCu;
        out->count = w1;
        out->is_imm = 1;
        out->nwords = sm501_cl_length_dwords(w0, w1);
        break;

    case SM501_CL_OP_LOAD_MEM_INDIR:
    case SM501_CL_OP_LOAD_REG_INDIR:
        out->dst = w0 & 0x0FFFFFFCu;
        out->count = w1;
        out->src = out->w[2] & 0x0FFFFFFCu; /* global bits 91:66 */
        out->addr = out->dst;
        out->addr2 = out->src;
        out->nwords = 4;
        break;

    case SM501_CL_OP_STATUS_TEST:
        out->mask = w0 & SM501_CL_STATUS_MASK;
        out->values = w1 & SM501_CL_STATUS_MASK;
        break;

    case SM501_CL_OP_FINISH:
        out->I = (uint8_t)(w0 & 1u);
        break;

    case SM501_CL_OP_GOTO:
    case SM501_CL_OP_GOSUB: {
        uint32_t field = w0 & 0x0FFFFFF8u; /* Addr[27:3] */
        out->R = (uint8_t)(w1 & 1u);       /* global bit 32 = w1[0] */
        out->addr = field;
        if (out->R) {
            out->is_relative = 1;
            out->offset = sm501_cl_sign28(field);
            out->target = pc + 8u + (uint32_t)out->offset;
        } else {
            out->target = field;
        }
        break;
    }

    case SM501_CL_OP_RETURN:
        break;

    case SM501_CL_OP_COND_JMP: {
        uint32_t field = w0 & 0x0FFFFFF8u;
        out->addr = field;
        out->condmask = w1;
        out->is_relative = 1; /* always relative, no R bit */
        out->offset = sm501_cl_sign28(field);
        out->target = pc + 8u + (uint32_t)out->offset;
        break;
    }

    default:
        /* Reserved opcode: leave nwords = 2. */
        break;
    }
}

/* ------------------------------------------------------------------ */
/* Core lifecycle and register assembly                                */
/* ------------------------------------------------------------------ */

static inline void sm501_cl_init(Sm501ClCore *c)
{
    memset(c, 0, sizeof(*c));
    c->max_steps = SM501_CL_DEFAULT_MAX_STEPS;
    c->last_result = SM501_CL_RUN_OK;
}

static inline void sm501_cl_start(Sm501ClCore *c, uint32_t pc)
{
    c->pc = pc & SM501_CL_CTRL_PC_MASK;
    c->running = true;
    c->steps = 0;
    c->finish_irq = false;
    c->last_result = SM501_CL_RUN_OK;
    c->error_pc = 0;
    c->error_code = 0;
}

/* 0x18 read-back: S/Idle status plus current PC. */
static inline uint32_t sm501_cl_read_control(const Sm501ClCore *c)
{
    uint32_t v = c->pc & SM501_CL_CTRL_PC_MASK;

    if (c->running) {
        v |= SM501_CL_CTRL_START;
    } else {
        v |= SM501_CL_CTRL_IDLE;
    }
    return v;
}

/* 0x24 read-back: hardware status bits, reserved positions masked out. */
static inline uint32_t sm501_cl_read_status(const Sm501ClCore *c,
                                            uint32_t hw_status)
{
    (void)c;
    return hw_status & SM501_CL_STATUS_MASK;
}

/* Forward declaration: sm501_cl_run is defined in the execution section. */
static inline Sm501ClResult sm501_cl_run(Sm501ClCore *c,
                                        const Sm501ClPort *p);

/* 0x18 write: update PC and, when S=1, start a synchronous run. */
static inline void sm501_cl_write_control(Sm501ClCore *c, uint32_t value,
                                          const Sm501ClPort *p)
{
    c->pc = value & SM501_CL_CTRL_PC_MASK;
    if (value & SM501_CL_CTRL_START) {
        sm501_cl_start(c, c->pc);
        (void)sm501_cl_run(c, p);
    }
}

/* ------------------------------------------------------------------ */
/* Execution                                                          */
/* ------------------------------------------------------------------ */

/*
 * Execute one command at c->pc. Returns RUN_OK when the PC has advanced and
 * the run should continue; RUN_WAIT/RUN_FINISHED/RUN_ERROR terminate the
 * current run. On RUN_WAIT the PC is held on the STATUS_TEST command so a
 * later retry can re-evaluate it.
 */
static inline Sm501ClResult sm501_cl_step(Sm501ClCore *c,
                                          const Sm501ClPort *p)
{
    uint32_t w0 = p->read_mem(p->opaque, c->pc);
    uint32_t w1 = p->read_mem(p->opaque, c->pc + 4);
    uint32_t w[4] = { w0, w1, 0, 0 };
    Sm501ClIns ins;

    sm501_cl_decode(w, c->pc, &ins);

    switch (ins.op) {
    case SM501_CL_OP_LOAD_MEM: {
        uint32_t addr = ins.addr; /* w0[27:1], bit0 is W */

        if (ins.W == 0) {
            p->write_mem(p->opaque, addr, ins.data);
        } else {
            /*
             * 16-bit Word write with active-high byte enables.
             * INFERRED byte order: B1 -> low byte (addr+0), B2 -> high byte
             * (addr+1), little-endian. When both enables are zero, write the
             * whole word (matches the assembler default and the prose).
             */
            uint32_t base = addr & ~3u;
            uint32_t shift = (addr & 3u) * 8u;
            uint32_t cur = p->read_mem(p->opaque, base);
            uint32_t mask = 0;

            if (ins.b1) {
                mask |= 0xFFu << shift;
            }
            if (ins.b2) {
                mask |= 0xFF00u << shift;
            }
            if (mask == 0) {
                mask = 0xFFFFu << shift;
            }
            p->write_mem(p->opaque, base,
                         (cur & ~mask) | ((ins.data << shift) & mask));
        }
        c->pc += 8;
        return SM501_CL_RUN_OK;
    }

    case SM501_CL_OP_LOAD_REG:
        /*
         * 0x1C is the software-defined Condition register consumed by
         * COND_JMP. Keep the core's copy authoritative and still notify the
         * device port so the MMIO layer can mirror/log the write.
         */
        if (ins.addr == SM501_CL_REG_CONDITION) {
            c->cond = ins.data;
        }
        p->write_reg(p->opaque, ins.addr, ins.data);
        c->pc += 8;
        return SM501_CL_RUN_OK;

    case SM501_CL_OP_LOAD_MEM_IMM: {
        uint32_t k;

        for (k = 0; k < ins.count; k++) {
            uint32_t d = p->read_mem(p->opaque, c->pc + 8 + k * 4);
            p->write_mem(p->opaque, ins.addr + k * 4, d);
        }
        c->pc += ins.nwords * 4;
        return SM501_CL_RUN_OK;
    }

    case SM501_CL_OP_LOAD_REG_IMM: {
        uint32_t k;

        for (k = 0; k < ins.count; k++) {
            uint32_t d = p->read_mem(p->opaque, c->pc + 8 + k * 4);
            p->write_reg(p->opaque, ins.addr + k * 4, d);
        }
        c->pc += ins.nwords * 4;
        return SM501_CL_RUN_OK;
    }

    case SM501_CL_OP_LOAD_MEM_INDIR: {
        uint32_t k;

        w[2] = p->read_mem(p->opaque, c->pc + 8);
        sm501_cl_decode(w, c->pc, &ins); /* refresh src from w2 */
        for (k = 0; k < ins.count; k++) {
            uint32_t d = p->read_mem(p->opaque, ins.src + k * 4);
            p->write_mem(p->opaque, ins.dst + k * 4, d);
        }
        c->pc += 16;
        return SM501_CL_RUN_OK;
    }

    case SM501_CL_OP_LOAD_REG_INDIR: {
        uint32_t k;

        w[2] = p->read_mem(p->opaque, c->pc + 8);
        sm501_cl_decode(w, c->pc, &ins);
        for (k = 0; k < ins.count; k++) {
            uint32_t d = p->read_mem(p->opaque, ins.src + k * 4);
            p->write_reg(p->opaque, ins.dst + k * 4, d);
        }
        c->pc += 16;
        return SM501_CL_RUN_OK;
    }

    case SM501_CL_OP_STATUS_TEST: {
        uint32_t hw = p->hw_status(p->opaque) & SM501_CL_STATUS_MASK;

        /* AND semantics: every masked bit must match its expected value. */
        if ((hw & ins.mask) != (ins.values & ins.mask)) {
            c->last_result = SM501_CL_RUN_WAIT;
            return SM501_CL_RUN_WAIT; /* hold PC, keep running */
        }
        c->pc += 8;
        return SM501_CL_RUN_OK;
    }

    case SM501_CL_OP_FINISH:
        if (ins.I) {
            c->finish_irq = true;
        }
        c->running = false;
        c->last_result = SM501_CL_RUN_FINISHED;
        return SM501_CL_RUN_FINISHED; /* PC stays on FINISH */

    case SM501_CL_OP_GOTO:
        c->pc = ins.target;
        return SM501_CL_RUN_OK;

    case SM501_CL_OP_GOSUB:
        c->ret_addr = c->pc + 8; /* next command -> 0x20 */
        c->pc = ins.target;
        return SM501_CL_RUN_OK;

    case SM501_CL_OP_RETURN:
        c->pc = c->ret_addr;
        return SM501_CL_RUN_OK;

    case SM501_CL_OP_COND_JMP: {
        /* RESULT = w1 mask AND [0x1C Condition register]; nonzero -> jump. */
        uint32_t result = ins.condmask & c->cond;

        if (result != 0) {
            c->pc = ins.target;
        } else {
            c->pc += 8;
        }
        return SM501_CL_RUN_OK;
    }

    default:
        c->error_pc = c->pc;
        c->error_code = ins.op;
        c->running = false;
        c->last_result = SM501_CL_RUN_ERROR;
        return SM501_CL_RUN_ERROR;
    }
}

/* Run until FINISH/WAIT/ERROR or the step guard trips. */
static inline Sm501ClResult sm501_cl_run(Sm501ClCore *c,
                                        const Sm501ClPort *p)
{
    uint32_t guard;

    if (!c->running) {
        return c->last_result;
    }
    guard = c->max_steps ? c->max_steps : SM501_CL_DEFAULT_MAX_STEPS;

    while (c->running && c->steps < guard) {
        Sm501ClResult r;

        c->steps++;
        r = sm501_cl_step(c, p);
        if (r != SM501_CL_RUN_OK) {
            return r;
        }
    }

    if (c->running) {
        c->error_pc = c->pc;
        c->error_code = 0xFFFFu; /* step limit */
        c->running = false;
        c->last_result = SM501_CL_RUN_ERROR;
        return SM501_CL_RUN_ERROR;
    }
    return c->last_result;
}

#endif /* HW_DISPLAY_SM501_CL_CORE_H */
