/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file mambo_trace.h
 * @brief Mambo 零依赖单头文件纳秒级硬件埋点库（SWD 非停核环形缓冲）
 *
 * 特点：
 * - 零外部头文件依赖（仅依赖标准 <stdint.h> / <stddef.h>，无需 CMSIS 或重编 Board SDK）
 * - 兼容 Zephyr、C99、C11、C++ 与 native_sim，支持多翻译单元同时 #include
 * - Cortex-M 下直接访问 CoreDebug DEMCR / DWT LAR / DWT CTRL / DWT CYCCNT / SCB ICSR
 * - 固定小端内存布局，供 Mambo Web IDE 经 SWD AHB-AP 实时采集并生成 Perfetto (.pftrace)
 *
 * mambo_trace_ring_t 固定字节偏移（小端）：
 *   +0x00 : uint32_t magic       (0x4D425452, 'MBTR')
 *   +0x04 : uint32_t version     (1)
 *   +0x08 : uint32_t cpu_hz      (CPU 主频 Hz)
 *   +0x0C : uint32_t capacity    (事件槽数量，必须为 2 的幂)
 *   +0x10 : uint32_t max_strings (字符串表容量)
 *   +0x14 : uint32_t str_len     (单个字符串槽字节数，含末尾 '\0'，4 字节对齐)
 *   +0x18 : uint32_t write_idx   (单调递增写入计数)
 *   +0x1C : uint32_t read_idx    (单调递增读取计数，供主机可选回写)
 *   +0x20 : uint32_t dropped     (溢出丢弃计数)
 *   +0x24 : uint32_t str_count   (已驻留字符串条数)
 *   +0x28 : char strings[max_strings][str_len]
 *   +0x28 + max_strings * str_len : mambo_trace_event_t events[capacity] (每条 16 字节)
 */

#ifndef ARES_TRACE_MAMBO_TRACE_H_
#define ARES_TRACE_MAMBO_TRACE_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAMBO_TRACE_MAGIC   0x4D425452u /* 'MBTR' */
#define MAMBO_TRACE_VERSION 1u

#ifndef MAMBO_TRACE_RING_CAPACITY
#define MAMBO_TRACE_RING_CAPACITY 512u
#endif

#ifndef MAMBO_TRACE_MAX_STRINGS
#define MAMBO_TRACE_MAX_STRINGS 64u
#endif

#ifndef MAMBO_TRACE_STR_LEN
#define MAMBO_TRACE_STR_LEN 24u
#endif

#define MAMBO_TRACE_STR_ID_INVALID 0xFFFFu

/* 事件类型枚举 */
enum mambo_trace_event_type {
	MAMBO_TRACE_EV_BEGIN = 1u,
	MAMBO_TRACE_EV_END = 2u,
	MAMBO_TRACE_EV_INSTANT = 3u,
	MAMBO_TRACE_EV_COUNTER_I32 = 4u,
	MAMBO_TRACE_EV_COUNTER_F32 = 5u,
};

/* 单条事件：固定 16 字节小端对齐布局 */
typedef struct {
	uint32_t cyccnt;    /* +0x00: DWT->CYCCNT 周期计数 */
	uint16_t type;      /* +0x04: enum mambo_trace_event_type */
	uint16_t str_id;    /* +0x06: strings[] 索引 */
	uint32_t value_u32; /* +0x08: i32 / IEEE-754 f32 位模式 / (SCB->ICSR & 0x1FF) */
	uint32_t reserved;  /* +0x0C: 保留字段，固定填 0 */
} mambo_trace_event_t;

/* 共享环形缓冲头及数据区（精确偏移见文件头注释） */
typedef struct {
	uint32_t magic;                                             /* +0x00 */
	uint32_t version;                                           /* +0x04 */
	uint32_t cpu_hz;                                            /* +0x08 */
	uint32_t capacity;                                          /* +0x0C */
	uint32_t max_strings;                                       /* +0x10 */
	uint32_t str_len;                                           /* +0x14 */
	volatile uint32_t write_idx;                                /* +0x18 */
	volatile uint32_t read_idx;                                 /* +0x1C */
	volatile uint32_t dropped;                                  /* +0x20 */
	volatile uint32_t str_count;                                /* +0x24 */
	char strings[MAMBO_TRACE_MAX_STRINGS][MAMBO_TRACE_STR_LEN]; /* +0x28 */
	mambo_trace_event_t events[MAMBO_TRACE_RING_CAPACITY]; /* +0x28 + max_strings*str_len */
} mambo_trace_ring_t;

/* 编译期布局与参数合法性校验（兼容 C99 / C11 / C++） */
#define MAMBO_TRACE_STATIC_ASSERT_(cond, name)                                                     \
	typedef char mambo_trace_assert_##name[(cond) ? 1 : -1]

MAMBO_TRACE_STATIC_ASSERT_((MAMBO_TRACE_RING_CAPACITY >= 2u) &&
				   ((MAMBO_TRACE_RING_CAPACITY &
				     (MAMBO_TRACE_RING_CAPACITY - 1u)) == 0u),
			   capacity_must_be_power_of_two);
MAMBO_TRACE_STATIC_ASSERT_((MAMBO_TRACE_MAX_STRINGS >= 1u) && (MAMBO_TRACE_MAX_STRINGS <= 65534u),
			   max_strings_range);
MAMBO_TRACE_STATIC_ASSERT_((MAMBO_TRACE_STR_LEN >= 4u) && ((MAMBO_TRACE_STR_LEN % 4u) == 0u),
			   str_len_aligned4);
MAMBO_TRACE_STATIC_ASSERT_(sizeof(mambo_trace_event_t) == 16u, event_size_16);
MAMBO_TRACE_STATIC_ASSERT_(offsetof(mambo_trace_ring_t, write_idx) == 0x18u, write_idx_offset);
MAMBO_TRACE_STATIC_ASSERT_(offsetof(mambo_trace_ring_t, str_count) == 0x24u, str_count_offset);
MAMBO_TRACE_STATIC_ASSERT_(offsetof(mambo_trace_ring_t, strings) == 0x28u, strings_offset);
MAMBO_TRACE_STATIC_ASSERT_(offsetof(mambo_trace_ring_t, events) ==
				   (0x28u + (MAMBO_TRACE_MAX_STRINGS * MAMBO_TRACE_STR_LEN)),
			   events_offset);

/**
 * 全局共享环形缓冲实例：
 * - 默认在 GCC / Clang 下通过 weak 符号声明，允许任意多个源文件直接 #include 本头文件而不产生
 *   multiple definition 链接错误。
 * - 如需显式控制存储位置，可在全局编译选项中定义 MAMBO_TRACE_EXTERNAL_STORAGE，
 *   并在单个 .c 文件中使用 MAMBO_TRACE_DEFINE_STORAGE()。
 */
#define MAMBO_TRACE_DEFINE_STORAGE() mambo_trace_ring_t __mambo_trace_ring

#if defined(MAMBO_TRACE_EXTERNAL_STORAGE)
extern mambo_trace_ring_t __mambo_trace_ring;
#elif defined(__GNUC__) || defined(__clang__)
__attribute__((weak, used)) mambo_trace_ring_t __mambo_trace_ring;
#else
extern mambo_trace_ring_t __mambo_trace_ring;
#endif

/* ===================== 架构硬件原语 ===================== */

#if defined(__arm__) || defined(__ARM_ARCH)

#define MAMBO_TRACE_REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define MAMBO_TRACE_DEMCR_ADDR       0xE000EDFCu
#define MAMBO_TRACE_DEMCR_TRCENA     (1u << 24)
#define MAMBO_TRACE_DWT_CTRL_ADDR    0xE0001000u
#define MAMBO_TRACE_DWT_CYCCNTENA    (1u << 0)
#define MAMBO_TRACE_DWT_CYCCNT_ADDR  0xE0001004u
#define MAMBO_TRACE_DWT_LAR_ADDR     0xE0001FB0u
#define MAMBO_TRACE_DWT_LAR_KEY      0xC5ACCE55u
#define MAMBO_TRACE_SCB_ICSR_ADDR    0xE000ED04u
#define MAMBO_TRACE_SCB_VECTACT_MASK 0x1FFu

static inline void mambo_trace_dwt_enable(void)
{
	/* 开启 CoreDebug 跟踪时钟，解锁 Cortex-M7 DWT，并使能 CYCCNT（不清零以免干扰内核） */
	MAMBO_TRACE_REG32(MAMBO_TRACE_DEMCR_ADDR) |= MAMBO_TRACE_DEMCR_TRCENA;
	MAMBO_TRACE_REG32(MAMBO_TRACE_DWT_LAR_ADDR) = MAMBO_TRACE_DWT_LAR_KEY;
	MAMBO_TRACE_REG32(MAMBO_TRACE_DWT_CTRL_ADDR) |= MAMBO_TRACE_DWT_CYCCNTENA;
}

static inline uint32_t mambo_trace_cyccnt(void)
{
	return MAMBO_TRACE_REG32(MAMBO_TRACE_DWT_CYCCNT_ADDR);
}

static inline uint32_t mambo_trace_active_irq(void)
{
	return MAMBO_TRACE_REG32(MAMBO_TRACE_SCB_ICSR_ADDR) & MAMBO_TRACE_SCB_VECTACT_MASK;
}

static inline uint32_t mambo_trace_irq_lock(void)
{
	uint32_t key = 0u;

#if defined(__GNUC__) || defined(__clang__)
	__asm__ volatile("mrs %0, primask\n\t"
			 "cpsid i"
			 : "=r"(key)
			 :
			 : "memory");
#endif
	return key;
}

static inline void mambo_trace_irq_unlock(uint32_t key)
{
#if defined(__GNUC__) || defined(__clang__)
	__asm__ volatile("msr primask, %0" : : "r"(key) : "memory");
#else
	(void)key;
#endif
}

static inline void mambo_trace_dmb(void)
{
#if defined(__GNUC__) || defined(__clang__)
	__asm__ volatile("dmb" : : : "memory");
#endif
}

#else /* 非 ARM 目标（如 native_sim / 主机测试） */

static inline void mambo_trace_dwt_enable(void)
{
}

static inline uint32_t mambo_trace_cyccnt(void)
{
	/* 使用写序号相关的单调伪周期计数，避免依赖 OS 时钟头文件且保持完全零警告 */
	return (__mambo_trace_ring.write_idx + 1u) * 1000u;
}

static inline uint32_t mambo_trace_active_irq(void)
{
	return 0u;
}

static inline uint32_t mambo_trace_irq_lock(void)
{
	return 0u;
}

static inline void mambo_trace_irq_unlock(uint32_t key)
{
	(void)key;
}

static inline void mambo_trace_dmb(void)
{
#if defined(__GNUC__) || defined(__clang__)
	__atomic_thread_fence(__ATOMIC_RELEASE);
#endif
}

#endif /* defined(__arm__) || defined(__ARM_ARCH) */

/* ===================== 核心实现 ===================== */

static inline uint32_t mambo_trace_float_to_u32(float value)
{
	union {
		float f;
		uint32_t u;
	} bits;

	bits.f = value;
	return bits.u;
}

static inline int mambo_trace_streq_slot(const char *slot, const char *name)
{
	uint32_t i;

	for (i = 0u; i < (MAMBO_TRACE_STR_LEN - 1u); i++) {
		char a = slot[i];
		char b = name[i];

		if (a != b) {
			return 0;
		}
		if (a == '\0') {
			return 1;
		}
	}
	return slot[MAMBO_TRACE_STR_LEN - 1u] == '\0';
}

static inline void mambo_trace_copy_slot(char *dst, const char *src)
{
	uint32_t i;

	for (i = 0u; i < (MAMBO_TRACE_STR_LEN - 1u); i++) {
		char c = src[i];

		dst[i] = c;
		if (c == '\0') {
			return;
		}
	}
	dst[MAMBO_TRACE_STR_LEN - 1u] = '\0';
}

static inline void mambo_trace_init(uint32_t cpu_hz)
{
	uint32_t key;

	mambo_trace_dwt_enable();

	key = mambo_trace_irq_lock();
	/* 先清 magic 防止初始化中途被 SWD 扫描到半初始化结构 */
	__mambo_trace_ring.magic = 0u;
	__mambo_trace_ring.version = MAMBO_TRACE_VERSION;
	__mambo_trace_ring.cpu_hz = cpu_hz;
	__mambo_trace_ring.capacity = MAMBO_TRACE_RING_CAPACITY;
	__mambo_trace_ring.max_strings = MAMBO_TRACE_MAX_STRINGS;
	__mambo_trace_ring.str_len = MAMBO_TRACE_STR_LEN;
	__mambo_trace_ring.write_idx = 0u;
	__mambo_trace_ring.read_idx = 0u;
	__mambo_trace_ring.dropped = 0u;
	__mambo_trace_ring.str_count = 0u;
	mambo_trace_dmb();
	__mambo_trace_ring.magic = MAMBO_TRACE_MAGIC;
	mambo_trace_irq_unlock(key);
}

static inline uint16_t mambo_trace_intern(const char *name)
{
	const char *safe_name = (name != NULL) ? name : "?";
	uint32_t count = __mambo_trace_ring.str_count;
	uint32_t i;
	uint32_t key;
	uint32_t cur_count;

	if (count > MAMBO_TRACE_MAX_STRINGS) {
		count = MAMBO_TRACE_MAX_STRINGS;
	}

	/* 无锁快速路径：已发布的字符串槽内容不可变，可安全并发读取 */
	for (i = 0u; i < count; i++) {
		if (mambo_trace_streq_slot(__mambo_trace_ring.strings[i], safe_name)) {
			return (uint16_t)i;
		}
	}

	/* 慢速路径：关中断二次查重并分配新槽位 */
	key = mambo_trace_irq_lock();
	cur_count = __mambo_trace_ring.str_count;
	if (cur_count > MAMBO_TRACE_MAX_STRINGS) {
		cur_count = MAMBO_TRACE_MAX_STRINGS;
	}
	for (i = count; i < cur_count; i++) {
		if (mambo_trace_streq_slot(__mambo_trace_ring.strings[i], safe_name)) {
			mambo_trace_irq_unlock(key);
			return (uint16_t)i;
		}
	}
	if (cur_count >= MAMBO_TRACE_MAX_STRINGS) {
		mambo_trace_irq_unlock(key);
		return MAMBO_TRACE_STR_ID_INVALID;
	}
	mambo_trace_copy_slot(__mambo_trace_ring.strings[cur_count], safe_name);
	mambo_trace_dmb();
	__mambo_trace_ring.str_count = cur_count + 1u;
	mambo_trace_irq_unlock(key);
	return (uint16_t)cur_count;
}

static inline void mambo_trace_record(uint16_t type, uint16_t str_id, uint32_t value_u32)
{
	uint32_t key;
	uint32_t idx;
	uint32_t ridx;
	mambo_trace_event_t *ev;

	if (__mambo_trace_ring.magic != MAMBO_TRACE_MAGIC) {
		return;
	}

	key = mambo_trace_irq_lock();
	idx = __mambo_trace_ring.write_idx;
	ev = &__mambo_trace_ring.events[idx & (MAMBO_TRACE_RING_CAPACITY - 1u)];
	ev->cyccnt = mambo_trace_cyccnt();
	ev->type = type;
	ev->str_id = str_id;
	ev->value_u32 = value_u32;
	ev->reserved = 0u;

	ridx = __mambo_trace_ring.read_idx;
	if ((ridx != 0u) && ((uint32_t)(idx - ridx) >= MAMBO_TRACE_RING_CAPACITY)) {
		__mambo_trace_ring.dropped = __mambo_trace_ring.dropped + 1u;
	}

	mambo_trace_dmb();
	__mambo_trace_ring.write_idx = idx + 1u;
	mambo_trace_irq_unlock(key);
}

static inline void mambo_trace_begin(const char *name)
{
	mambo_trace_record((uint16_t)MAMBO_TRACE_EV_BEGIN, mambo_trace_intern(name),
			   mambo_trace_active_irq());
}

static inline void mambo_trace_end(const char *name)
{
	mambo_trace_record((uint16_t)MAMBO_TRACE_EV_END, mambo_trace_intern(name),
			   mambo_trace_active_irq());
}

static inline void mambo_trace_instant(const char *name)
{
	mambo_trace_record((uint16_t)MAMBO_TRACE_EV_INSTANT, mambo_trace_intern(name),
			   mambo_trace_active_irq());
}

static inline void mambo_trace_counter_i32(const char *name, int32_t value)
{
	mambo_trace_record((uint16_t)MAMBO_TRACE_EV_COUNTER_I32, mambo_trace_intern(name),
			   (uint32_t)value);
}

static inline void mambo_trace_counter_f32(const char *name, float value)
{
	mambo_trace_record((uint16_t)MAMBO_TRACE_EV_COUNTER_F32, mambo_trace_intern(name),
			   mambo_trace_float_to_u32(value));
}

typedef struct {
	uint16_t str_id;
} mambo_trace_scope_t;

static inline mambo_trace_scope_t mambo_trace_scope_enter(const char *name)
{
	mambo_trace_scope_t scope;

	scope.str_id = mambo_trace_intern(name);
	mambo_trace_record((uint16_t)MAMBO_TRACE_EV_BEGIN, scope.str_id, mambo_trace_active_irq());
	return scope;
}

static inline void mambo_trace_scope_exit(const mambo_trace_scope_t *scope)
{
	mambo_trace_record((uint16_t)MAMBO_TRACE_EV_END, scope->str_id, mambo_trace_active_irq());
}

/* ===================== 用户埋点宏 ===================== */

#define MAMBO_TRACE_CONCAT_INNER_(a, b) a##b
#define MAMBO_TRACE_CONCAT_(a, b)       MAMBO_TRACE_CONCAT_INNER_(a, b)

#if defined(MAMBO_TRACE_DISABLE)

#define MAMBO_TRACE_INIT(cpu_hz)             ((void)(cpu_hz))
#define MAMBO_TRACE_BEGIN(name)              ((void)(name))
#define MAMBO_TRACE_END(name)                ((void)(name))
#define MAMBO_TRACE_INSTANT(name)            ((void)(name))
#define MAMBO_TRACE_COUNTER(name, val_i32)   ((void)(name), (void)(val_i32))
#define MAMBO_TRACE_COUNTER_F(name, val_f32) ((void)(name), (void)(val_f32))
#define MAMBO_TRACE_SCOPE(name)              ((void)(name))

#else

#define MAMBO_TRACE_INIT(cpu_hz)             mambo_trace_init((uint32_t)(cpu_hz))
#define MAMBO_TRACE_BEGIN(name)              mambo_trace_begin((name))
#define MAMBO_TRACE_END(name)                mambo_trace_end((name))
#define MAMBO_TRACE_INSTANT(name)            mambo_trace_instant((name))
#define MAMBO_TRACE_COUNTER(name, val_i32)   mambo_trace_counter_i32((name), (int32_t)(val_i32))
#define MAMBO_TRACE_COUNTER_F(name, val_f32) mambo_trace_counter_f32((name), (float)(val_f32))

#if defined(__GNUC__) || defined(__clang__)
#define MAMBO_TRACE_SCOPE(name)                                                                    \
	const mambo_trace_scope_t MAMBO_TRACE_CONCAT_(mambo_trace_scope_var_, __LINE__)            \
		__attribute__((unused, cleanup(mambo_trace_scope_exit))) =                         \
			mambo_trace_scope_enter((name))
#else
#define MAMBO_TRACE_SCOPE(name) mambo_trace_begin((name))
#endif

#endif /* defined(MAMBO_TRACE_DISABLE) */

#ifdef __cplusplus
}
#endif

#endif /* ARES_TRACE_MAMBO_TRACE_H_ */
