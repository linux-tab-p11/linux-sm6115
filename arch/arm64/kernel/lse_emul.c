// SPDX-License-Identifier: GPL-2.0-only
/*
 * Emulation of the ARMv8.1 LSE atomic instructions for EL0 on CPUs without
 * them, for running userspace built for ARMv8.1+ on ARMv8.0 cores.
 *
 * Each instruction is emulated with an exclusive load/store loop on the user
 * address, so it stays atomic with respect to other CPUs using either the
 * emulated instructions or LL/SC. All variants are given full barrier
 * semantics, which is stronger than any acquire/release combination.
 */

#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/printk.h>
#include <linux/ratelimit.h>
#include <linux/sched.h>
#include <linux/pid.h>
#include <linux/uaccess.h>

#include <asm/insn.h>
#include <asm/ptrace.h>
#include <asm/traps.h>

#define LSE_MAX_LOOPS	128

/*
 * Compare and exchange at a user address: stores @new if the value is @old.
 * Returns 0 and the value found in *@cur, -EAGAIN if the store kept failing
 * or -EFAULT.
 */
#define LSE_CMPXCHG(name, sfx, w)					\
static int lse_cmpxchg_##name(void __user *uaddr, u64 old, u64 new,	\
			     u64 *cur)					\
{									\
	unsigned int loops = LSE_MAX_LOOPS;				\
	int ret = 0;							\
	u64 val, tmp;							\
									\
	uaccess_enable_privileged();					\
	asm volatile("// lse_cmpxchg_" #name "\n"			\
"	dmb	ish\n"							\
"1:	ldxr" #sfx "	%" #w "[val], [%[uaddr]]\n"			\
"	cmp	%" #w "[val], %" #w "[old]\n"				\
"	b.ne	3f\n"							\
"2:	stlxr" #sfx "	%w[tmp], %" #w "[new], [%[uaddr]]\n"		\
"	cbz	%w[tmp], 3f\n"						\
"	sub	%w[loops], %w[loops], %w[tmp]\n"			\
"	cbnz	%w[loops], 1b\n"					\
"	mov	%w[ret], %w[err]\n"					\
"3:	dmb	ish\n"							\
"4:\n"									\
	_ASM_EXTABLE_UACCESS_ERR(1b, 4b, %w[ret])			\
	_ASM_EXTABLE_UACCESS_ERR(2b, 4b, %w[ret])			\
	: [ret] "+r" (ret), [val] "=&r" (val), [tmp] "=&r" (tmp),	\
	  [loops] "+r" (loops)						\
	: [uaddr] "r" (uaddr), [old] "r" (old), [new] "r" (new),	\
	  [err] "Ir" (-EAGAIN)						\
	: "cc", "memory");						\
	uaccess_disable_privileged();					\
									\
	*cur = val;							\
	return ret;							\
}

LSE_CMPXCHG(8, b, w)
LSE_CMPXCHG(16, h, w)
LSE_CMPXCHG(32, , w)
LSE_CMPXCHG(64, , x)

static int lse_cmpxchg(void __user *uaddr, unsigned int size, u64 old,
		       u64 new, u64 *cur)
{
	switch (size) {
	case 0:
		return lse_cmpxchg_8(uaddr, old, new, cur);
	case 1:
		return lse_cmpxchg_16(uaddr, old, new, cur);
	case 2:
		return lse_cmpxchg_32(uaddr, old, new, cur);
	default:
		return lse_cmpxchg_64(uaddr, old, new, cur);
	}
}

static u64 lse_sext(u64 val, unsigned int size)
{
	unsigned int bits = 8 << size;

	return bits == 64 ? val : (u64)((s64)(val << (64 - bits)) >> (64 - bits));
}

static u64 lse_op(unsigned int op, u64 old, u64 arg, unsigned int size)
{
	u64 mask = size == 3 ? ~0ULL : GENMASK_ULL((8 << size) - 1, 0);
	s64 sold = lse_sext(old, size), sarg = lse_sext(arg & mask, size);

	switch (op) {
	case 0: /* LDADD */
		return (old + arg) & mask;
	case 1: /* LDCLR */
		return old & ~arg & mask;
	case 2: /* LDEOR */
		return (old ^ arg) & mask;
	case 3: /* LDSET */
		return (old | arg) & mask;
	case 4: /* LDSMAX */
		return (sold > sarg ? old : arg) & mask;
	case 5: /* LDSMIN */
		return (sold < sarg ? old : arg) & mask;
	case 6: /* LDUMAX */
		return (old > (arg & mask) ? old : arg) & mask;
	case 7: /* LDUMIN */
		return (old < (arg & mask) ? old : arg) & mask;
	default: /* SWP */
		return arg & mask;
	}
}

static u64 lse_reg(struct pt_regs *regs, unsigned int r)
{
	return r == 31 ? 0 : regs->regs[r];
}

static void lse_set_reg(struct pt_regs *regs, unsigned int r, u64 val)
{
	if (r != 31)
		regs->regs[r] = val;
}

bool try_emulate_lse(struct pt_regs *regs, u32 insn)
{
	static DEFINE_RATELIMIT_STATE(ratelimit, 60 * HZ, 1);
	unsigned int size = insn >> 30, rs = (insn >> 16) & 31;
	unsigned int rn = (insn >> 5) & 31, rt = insn & 31;
	u64 mask = size == 3 ? ~0ULL : GENMASK_ULL((8 << size) - 1, 0);
	void __user *uaddr;
	u64 old, new, cur;
	unsigned int op;
	bool cas;
	int ret;

	if ((insn & 0x3fa07c00) == 0x08a07c00) {
		/* CAS{A,L,AL}{B,H}: size 001000 1 L 1 Rs o0 11111 Rn Rt */
		cas = true;
		op = 0;
	} else if ((insn & 0x3f200c00) == 0x38200000) {
		/* LD<op>{A,L,AL}{B,H}, SWP: size 111000 A R 1 Rs o3 opc 00 Rn Rt */
		unsigned int o3 = (insn >> 15) & 1, opc = (insn >> 12) & 7;

		if (o3 && opc)	/* LDAPR and reserved encodings */
			return false;
		cas = false;
		op = o3 ? 8 : opc;
	} else {
		return false;
	}

	if (!user_mode(regs) || compat_user_mode(regs))
		return false;

	if (__ratelimit(&ratelimit))
		pr_info("%s[%d]: emulating LSE atomic %08x at %llx\n",
			current->comm, task_pid_nr(current), insn, regs->pc);

	uaddr = (void __user *)(rn == 31 ? regs->sp : regs->regs[rn]);
	uaddr = untagged_addr(uaddr);
	if (!access_ok(uaddr, 1 << size) || ((unsigned long)uaddr & ((1 << size) - 1))) {
		arm64_notify_segfault((unsigned long)uaddr);
		return true;
	}

	if (cas) {
		/* Rs: compare value and result, Rt: new value */
		ret = lse_cmpxchg(uaddr, size, lse_reg(regs, rs) & mask,
				  lse_reg(regs, rt) & mask, &cur);
		if (ret == -EAGAIN)
			return true;	/* re-execute */
		if (ret) {
			arm64_notify_segfault((unsigned long)uaddr);
			return true;
		}
		lse_set_reg(regs, rs, cur & mask);
	} else {
		/* Rs: operand, Rt: old value */
		/* First guess of the old value, checked by the exchange */
		ret = lse_cmpxchg(uaddr, size, 0, 0, &old);
		if (ret && ret != -EAGAIN) {
			arm64_notify_segfault((unsigned long)uaddr);
			return true;
		}
		for (;;) {
			new = lse_op(op, old, lse_reg(regs, rs), size);
			ret = lse_cmpxchg(uaddr, size, old, new, &cur);
			if (ret == -EAGAIN)
				return true;
			if (ret) {
				arm64_notify_segfault((unsigned long)uaddr);
				return true;
			}
			if ((cur & mask) == old)
				break;
			old = cur & mask;
		}
		lse_set_reg(regs, rt, old);
	}

	arm64_skip_faulting_instruction(regs, AARCH64_INSN_SIZE);
	return true;
}
