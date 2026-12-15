/* 시스템 소프트웨어 과제 3: 선점형 EDF RTOS 스케줄러 + Priority Inversion 해결 (DPIP)
 *
 * 검증 모드 선택 (아래 TEST_MODE 숫자를 1, 2, 3으로 변경하여 검증)
 *   - TEST_MODE 1 : [확인 1] 과제 2 집합 A (89/18, 75/14, 63/12, 53/10, U=0.7681) -> 3주기(267틱) 이상 무결성 확인
 *   - TEST_MODE 2 : [확인 2] 고이용률 비배수 집합 (50/12, 40/10, 25/6, 16/4, U=0.9800) -> 3주기(150틱) 이상 무결성 확인
 *   - TEST_MODE 3 : [추가 검증] Priority Inversion 발생 시나리오 및 동적 우선순위 상속(DPIP) 동작 검증
 */
#define TEST_MODE       1

#define TIMER_BASE      0xFF202000
#define MSWI_BASE       0xFF202110
#define HEX3_0_BASE     0xFF200020
#define JTAG_UART_BASE  0xFF201000
#define PIXEL_BUF_BASE  0x08000000
#define IRQ_TIMER       16
#define IRQ_MSWI        3
#define MCAUSE_INT      0x80000000u

#define TICK_PERIOD     20000000
#define MAX_TASK        4
#define MAX_MUTEX       2
#define STACK_SIZE      2048
#define FRAME_WORDS     32

#define SCREEN_W        160
#define SCREEN_H        120
#define X_MAX           (SCREEN_W - 1)
#define TASK_PITCH      15
#define RUN_RAISE       10
#define WHITE           0xFFFF

/* T_BLOCKED: 뮤텍스(공유 자원) 대기를 위해 추가된 상태 */
enum { T_NONE = 0, T_READY, T_RUNNING, T_WAITING, T_BLOCKED };

typedef struct {
    unsigned int period;
    unsigned int exec;
    unsigned int exec_ticks;
    unsigned int remain;
    int state;
    int pending;
    unsigned int sp;
    unsigned int miss;
    /* [과제 3] EDF 및 Priority Inversion 해결을 위한 확장 필드 */
    unsigned int deadline;      /* 현재 작업(Job)의 절대 데드라인 (틱) */
    unsigned int eff_deadline;  /* 유효 데드라인: min(자신의 deadline, 대기 중인 태스크들의 deadline) */
    int waiting_mutex;          /* 현재 대기 중인 뮤텍스 ID (-1이면 대기 없음) */
} tcb_t;

typedef struct {
    int locked;                 /* 1이면 잠김, 0이면 해제 */
    int owner;                  /* 현재 뮤텍스를 소유한 태스크 ID (0이면 없음) */
} mutex_t;

tcb_t tcb[MAX_TASK + 1];
mutex_t mutexes[MAX_MUTEX];
static unsigned char stacks[MAX_TASK][STACK_SIZE] __attribute__((aligned(16)));

int                   num_task = 0;
volatile int          current_task = 0;
volatile unsigned int tick_count = 0;
int                   scheduler_started = 0;

volatile int *timer_ptr = (int *)TIMER_BASE;
volatile int *mswi_ptr  = (int *)MSWI_BASE;
volatile int *uart_ptr  = (int *)JTAG_UART_BASE;

extern void trap_entry(void);
unsigned int trap_handler(unsigned int sp);
void task_exit(void);

asm(
    ".section .text\n"
    ".align 2\n"
    ".globl trap_entry\n"
    "trap_entry:\n"
    "    addi  sp, sp, -128\n"
    "    sw    ra,    4(sp)\n"
    "    sw    t0,   20(sp)\n"
    "    sw    t1,   24(sp)\n"
    "    sw    t2,   28(sp)\n"
    "    sw    s0,   32(sp)\n"
    "    sw    s1,   36(sp)\n"
    "    sw    a0,   40(sp)\n"
    "    sw    a1,   44(sp)\n"
    "    sw    a2,   48(sp)\n"
    "    sw    a3,   52(sp)\n"
    "    sw    a4,   56(sp)\n"
    "    sw    a5,   60(sp)\n"
    "    sw    a6,   64(sp)\n"
    "    sw    a7,   68(sp)\n"
    "    sw    s2,   72(sp)\n"
    "    sw    s3,   76(sp)\n"
    "    sw    s4,   80(sp)\n"
    "    sw    s5,   84(sp)\n"
    "    sw    s6,   88(sp)\n"
    "    sw    s7,   92(sp)\n"
    "    sw    s8,   96(sp)\n"
    "    sw    s9,  100(sp)\n"
    "    sw    s10, 104(sp)\n"
    "    sw    s11, 108(sp)\n"
    "    sw    t3,  112(sp)\n"
    "    sw    t4,  116(sp)\n"
    "    sw    t5,  120(sp)\n"
    "    sw    t6,  124(sp)\n"
    "    csrr  t0, mepc\n"
    "    sw    t0,    0(sp)\n"
    "    mv    a0, sp\n"
    "    call  trap_handler\n"
    "    mv    sp, a0\n"
    "    lw    t0,    0(sp)\n"
    "    csrw  mepc, t0\n"
    "    lw    ra,    4(sp)\n"
    "    lw    t0,   20(sp)\n"
    "    lw    t1,   24(sp)\n"
    "    lw    t2,   28(sp)\n"
    "    lw    s0,   32(sp)\n"
    "    lw    s1,   36(sp)\n"
    "    lw    a0,   40(sp)\n"
    "    lw    a1,   44(sp)\n"
    "    lw    a2,   48(sp)\n"
    "    lw    a3,   52(sp)\n"
    "    lw    a4,   56(sp)\n"
    "    lw    a5,   60(sp)\n"
    "    lw    a6,   64(sp)\n"
    "    lw    a7,   68(sp)\n"
    "    lw    s2,   72(sp)\n"
    "    lw    s3,   76(sp)\n"
    "    lw    s4,   80(sp)\n"
    "    lw    s5,   84(sp)\n"
    "    lw    s6,   88(sp)\n"
    "    lw    s7,   92(sp)\n"
    "    lw    s8,   96(sp)\n"
    "    lw    s9,  100(sp)\n"
    "    lw    s10, 104(sp)\n"
    "    lw    s11, 108(sp)\n"
    "    lw    t3,  112(sp)\n"
    "    lw    t4,  116(sp)\n"
    "    lw    t5,  120(sp)\n"
    "    lw    t6,  124(sp)\n"
    "    addi  sp, sp, 128\n"
    "    mret\n"
);

/* ===== 화면 출력 (VGA pixel buffer) ===== */
static inline volatile short *pixel_addr(int x, int y)
{
    return (volatile short *)(PIXEL_BUF_BASE + (y << 9) + (x << 1));
}

void plot_pixel(int x, int y, short color)
{
    *pixel_addr(x, y) = color;
}

void draw_vline(int x, int y1, int y2, short color)
{
    for (int y = y1; y <= y2; y++)
        plot_pixel(x, y, color);
}

void clear_screen(void)
{
    for (int y = 0; y < SCREEN_H; y++) {
        volatile int *p = (volatile int *)pixel_addr(0, y);
        for (int i = 0; i < SCREEN_W / 2; i++)
            p[i] = 0;
    }
}

void scroll_left(int y_top, int y_bottom)
{
    for (int y = y_top; y <= y_bottom; y++) {
        volatile unsigned int *p = (volatile unsigned int *)pixel_addr(0, y);
        unsigned int cur = p[0];
        for (int i = 0; i < SCREEN_W / 2 - 1; i++) {
            unsigned int next = p[i + 1];
            p[i] = (cur >> 16) | (next << 16);
            cur = next;
        }
        p[SCREEN_W / 2 - 1] = cur >> 16;
    }
}

static void draw_column(int col, int prev, int cur)
{
    int x = (col <= X_MAX) ? col : X_MAX;

    for (int id = 1; id <= num_task; id++) {
        int base = id * TASK_PITCH;
        if (id != cur)        plot_pixel(x, base, WHITE);
        else if (prev != cur) draw_vline(x, base - RUN_RAISE, base, WHITE);
        else                  plot_pixel(x, base - RUN_RAISE, WHITE);
    }
    if (prev > 0 && prev != cur && x > 0)
        draw_vline(x - 1, prev * TASK_PITCH - RUN_RAISE, prev * TASK_PITCH, WHITE);
}

/* ===== JTAG UART 출력 ===== */
void put_jtag(char c)
{
    while ((uart_ptr[1] & 0xFFFF0000) == 0) ;
    uart_ptr[0] = c;
}

void put_str(const char *s) { while (*s) put_jtag(*s++); }

void put_dec(unsigned int v)
{
    char buf[10];
    int n = 0;
    do { buf[n++] = '0' + v % 10; v /= 10; } while (v);
    while (n) put_jtag(buf[--n]);
}

void log_line(const char *pre, int n, const char *post, int m)
{
    unsigned int mie;
    asm volatile("csrrci %0, mstatus, 0x8" : "=r"(mie) : : "memory");
    unsigned int t = tick_count;
    put_jtag('[');
    for (unsigned int d = 1000; d; d /= 10) put_jtag('0' + (t / d) % 10);
    put_str("] ");
    put_str(pre);
    if (n >= 0) put_dec((unsigned int)n);
    put_str(post);
    if (m >= 0) { put_jtag(' '); put_dec((unsigned int)m); }
    put_jtag('\n');
    if (mie & 0x8) asm volatile("csrsi mstatus, 0x8" : : : "memory");
}

/* ===== 유효 데드라인 재계산 (Priority Inheritance 불변식 유지) ===== */
static void recompute_eff_deadline(int id)
{
    if (id < 1 || id > num_task) return;
    unsigned int best = tcb[id].deadline;

    for (int m = 0; m < MAX_MUTEX; m++) {
        if (!mutexes[m].locked || mutexes[m].owner != id) continue;
        for (int w = 1; w <= num_task; w++) {
            if (tcb[w].state == T_BLOCKED && tcb[w].waiting_mutex == m) {
                if (tcb[w].eff_deadline < best)
                    best = tcb[w].eff_deadline;
            }
        }
    }
    tcb[id].eff_deadline = best;
}

/* ===== [과제 3] EDF + DPIP 우선순위 비교 함수 ===== */
static int higher_prio(int a, int b)
{
    /* 1순위(EDF 핵심 규칙): 유효 절대 데드라인(eff_deadline)이 더 임박한 태스크 우선 */
    if (tcb[a].eff_deadline != tcb[b].eff_deadline)
        return tcb[a].eff_deadline < tcb[b].eff_deadline;
    /* 2순위(동률 처리): 상대 주기(period)가 짧은 태스크 우선 */
    if (tcb[a].period != tcb[b].period)
        return tcb[a].period < tcb[b].period;
    /* 3순위(동률 처리): 실행 시간(exec)이 짧은 태스크 우선 */
    if (tcb[a].exec != tcb[b].exec)
        return tcb[a].exec < tcb[b].exec;
    /* 4순위(동률 처리): 태스크 ID가 작은 쪽 우선 */
    return a < b;
}

/* ===== [과제 3] EDF 주기 도래 처리 및 절대 데드라인 갱신 ===== */
static void release_tasks(void)
{
    for (int id = 1; id <= num_task; id++) {
        tcb_t *t = &tcb[id];
        if (t->state == T_NONE || tick_count % t->period != 0) continue;
        if (t->state == T_WAITING) {
            t->state    = T_READY;
            t->remain   = t->exec_ticks;
            t->deadline = tick_count + t->period;
            recompute_eff_deadline(id);
        } else if (t->remain == 0 && t->state != T_BLOCKED) {
            t->pending  = 1;
            t->deadline = tick_count + t->period;
            recompute_eff_deadline(id);
        } else {
            t->miss++;
            log_line("TASK ", id, " DEADLINE MISS-MISS-MISS-MISS-MISS-MISS-MISS", (int)t->miss);
        }
    }
}

static int pick_task(void)
{
    int best = 0;
    for (int id = 1; id <= num_task; id++) {
        if (tcb[id].state != T_READY && tcb[id].state != T_RUNNING) continue;
        if (best == 0 || higher_prio(id, best)) best = id;
    }
    return best;
}

static int tick(void)
{
    static int prev_owner = -1;
    int cur = current_task;
    int finishing = 0;

    *timer_ptr = 0;
    tick_count++;

    if (cur != 0 && tcb[cur].remain > 0 && --tcb[cur].remain == 0)
        finishing = 1;
    release_tasks();

    int col = (int)tick_count - 1;
    if (col > X_MAX)
        scroll_left(0, num_task * TASK_PITCH);
    draw_column(col, prev_owner, cur);
    prev_owner = cur;

    return finishing;
}

unsigned int trap_handler(unsigned int sp)
{
    unsigned int mcause;
    asm volatile("csrr %0, mcause" : "=r"(mcause));

    if (mcause == (MCAUSE_INT | IRQ_TIMER)) {
        if (tick()) return sp;
    } else if (mcause == (MCAUSE_INT | IRQ_MSWI)) {
        *mswi_ptr = 0;
    } else {
        put_str("TRAP !!!");
        for (;;) ;
    }

    int prev = current_task;
    int next = pick_task();
    tcb[prev].sp = sp;
    if (next != prev) {
        log_line("CONTEXT SWITCH TO ", next, "", -1);
        if (tcb[prev].state == T_RUNNING) tcb[prev].state = T_READY;
        tcb[next].state = T_RUNNING;
        current_task = next;
    }
    return tcb[next].sp;
}

static void yield(void)
{
    *mswi_ptr = 1;
    while (*mswi_ptr & 1) ;
}

/* ===== Priority Inversion 해결용 커널 뮤텍스 API (DPIP) ===== */
void mutex_init(void)
{
    for (int m = 0; m < MAX_MUTEX; m++) {
        mutexes[m].locked = 0;
        mutexes[m].owner  = 0;
    }
}

void mutex_lock(int mid)
{
    if (mid < 0 || mid >= MAX_MUTEX) return;
    asm volatile("csrci mstatus, 0x8" ::: "memory");

    if (!mutexes[mid].locked) {
        mutexes[mid].locked = 1;
        mutexes[mid].owner  = current_task;
        asm volatile("csrsi mstatus, 0x8" ::: "memory");
        return;
    }

    /* 이미 잠겨 있으면 현재 태스크를 T_BLOCKED로 전환하고 소유자에게 데드라인 상속 */
    int me = current_task;
    tcb[me].state = T_BLOCKED;
    tcb[me].waiting_mutex = mid;

    int curr = me;
    while (tcb[curr].waiting_mutex >= 0) {
        int m = tcb[curr].waiting_mutex;
        int own = mutexes[m].owner;
        if (own <= 0) break;
        unsigned int before = tcb[own].eff_deadline;
        recompute_eff_deadline(own);
        if (tcb[own].eff_deadline < before) {
            log_line("PI BOOST: TASK ", own, " INHERITED DEADLINE", (int)tcb[own].eff_deadline);
        }
        curr = own;
    }

    asm volatile("csrsi mstatus, 0x8" ::: "memory");
    yield();
}

void mutex_unlock(int mid)
{
    if (mid < 0 || mid >= MAX_MUTEX) return;
    asm volatile("csrci mstatus, 0x8" ::: "memory");

    int me = current_task;
    if (!mutexes[mid].locked || mutexes[mid].owner != me) {
        asm volatile("csrsi mstatus, 0x8" ::: "memory");
        return;
    }

    /* 해당 뮤텍스를 기다리는 태스크 중 EDF 기준 최고 우선순위 대기자 탐색 */
    int next_owner = 0;
    for (int id = 1; id <= num_task; id++) {
        if (tcb[id].state == T_BLOCKED && tcb[id].waiting_mutex == mid) {
            if (next_owner == 0 || higher_prio(id, next_owner))
                next_owner = id;
        }
    }

    if (next_owner != 0) {
        mutexes[mid].owner = next_owner;
        tcb[next_owner].state = T_READY;
        tcb[next_owner].waiting_mutex = -1;
        recompute_eff_deadline(me);
        recompute_eff_deadline(next_owner);
        log_line("PI RESTORE: TASK ", me, " DEADLINE RESTORED TO", (int)tcb[me].eff_deadline);
    } else {
        mutexes[mid].locked = 0;
        mutexes[mid].owner  = 0;
        recompute_eff_deadline(me);
    }

    asm volatile("csrsi mstatus, 0x8" ::: "memory");
    yield();
}

void wait_next_period(void)
{
    asm volatile("csrci mstatus, 0x8" ::: "memory");
    tcb_t *t = &tcb[current_task];
    if (t->pending) {
        t->pending = 0;
        t->remain  = t->exec_ticks;
    } else {
        t->state = T_WAITING;
    }
    asm volatile("csrsi mstatus, 0x8" ::: "memory");
    yield();
}

void task_exit(void)
{
    asm volatile("csrci mstatus, 0x8" ::: "memory");
    tcb[current_task].state = T_NONE;
    asm volatile("csrsi mstatus, 0x8" ::: "memory");
    yield();
    for (;;) ;
}

void hex_step(int id)
{
    static unsigned int  hex_shadow;
    static unsigned char pos[MAX_TASK + 1];
    if (id < 1 || id > 4) return;

    int shift = (id - 1) * 8;
    unsigned int mie;
    asm volatile("csrrci %0, mstatus, 0x8" : "=r"(mie) : : "memory");
    hex_shadow = (hex_shadow & ~(0xFFu << shift)) | ((1u << pos[id]) << shift);
    *(volatile unsigned int *)HEX3_0_BASE = hex_shadow;
    if (mie & 0x8) asm volatile("csrsi mstatus, 0x8" : : : "memory");
    pos[id] = (pos[id] + 1) % 6;
}

/* 일반 주기 태스크 본문 (TC-01, TC-02 및 비공유 태스크용) */
void task_body(int id, unsigned int exec_ticks)
{
    for (;;) {
        unsigned int seen = tick_count;
        unsigned int used = 0;

        log_line("TASK ", id, " START", -1);
        hex_step(id);

        while (used < exec_ticks) {
            unsigned int now = tick_count;
            if (now != seen) {
                used++;
                seen = now;
            }
        }

        log_line("TASK ", id, " END", -1);
        wait_next_period();
    }
}

/* 임계 구역(Mutex 0)을 사용하는 태스크 본문 (TC-03 Priority Inversion 검증용) */
void task_cs_body(int id, unsigned int exec_ticks)
{
    unsigned int cs_start = 1;
    unsigned int cs_end   = (exec_ticks > 2) ? (exec_ticks - 1) : exec_ticks;

    for (;;) {
        unsigned int seen = tick_count;
        unsigned int used = 0;
        int holding = 0;

        log_line("TASK ", id, " START", -1);
        hex_step(id);

        while (used < exec_ticks) {
            if (!holding && used == cs_start) {
                mutex_lock(0);
                holding = 1;
                seen = tick_count;
            }
            if (holding && used == cs_end) {
                mutex_unlock(0);
                holding = 0;
                seen = tick_count;
            }
            unsigned int now = tick_count;
            if (now != seen) {
                used++;
                seen = now;
            }
        }
        if (holding) mutex_unlock(0);

        log_line("TASK ", id, " END", -1);
        wait_next_period();
    }
}

int create_task(void (*func)(int, unsigned int), unsigned int period_ticks, unsigned int exec_cycles)
{
    if (func == 0 || period_ticks == 0 || exec_cycles == 0) return 0;
    if (num_task >= MAX_TASK || scheduler_started) return 0;

    int id = ++num_task;
    tcb_t *t = &tcb[id];
    t->period = period_ticks;
    t->exec   = exec_cycles;
    t->exec_ticks = (exec_cycles + TICK_PERIOD - 1) / TICK_PERIOD;
    t->remain = t->exec_ticks;
    t->pending = 0;
    t->state  = T_READY;
    t->miss   = 0;
    /* [과제 3] EDF 초기 절대 데드라인 설정 (틱 0 릴리즈 기준) */
    t->deadline      = period_ticks;
    t->eff_deadline  = period_ticks;
    t->waiting_mutex = -1;

    unsigned int *frame = (unsigned int *)&stacks[id - 1][STACK_SIZE] - FRAME_WORDS;
    for (int i = 0; i < FRAME_WORDS; i++) frame[i] = 0;
    frame[0]  = (unsigned int)func;
    frame[1]  = (unsigned int)task_exit;
    frame[10] = (unsigned int)id;
    frame[11] = t->exec_ticks;
    t->sp = (unsigned int)frame;

    put_str("TASK ");        put_dec((unsigned int)id);
    put_str(" CREATED period="); put_dec(period_ticks);
    put_str(" ticks, exec=");    put_dec(t->exec_ticks);
    put_str(" ticks\n");
    return id;
}

void start_scheduler(void)
{
    scheduler_started = 1;
    tcb[0].state = T_RUNNING;
    current_task = 0;
    tick_count = 0;

    asm volatile("csrw mtvec, %0" :: "r"(trap_entry));

    *mswi_ptr = 0;
    *(timer_ptr + 1) = 0x8;
    *timer_ptr = 0;
    *(timer_ptr + 2) = (TICK_PERIOD - 1) & 0xFFFF;
    *(timer_ptr + 3) = ((TICK_PERIOD - 1) >> 16) & 0xFFFF;
    *(timer_ptr + 1) = 0x7;

    asm volatile("csrs mie, %0" :: "r"((1 << IRQ_TIMER) | (1 << IRQ_MSWI)));
    asm volatile("csrsi mstatus, 0x8");

    yield();
}

int main(void)
{
    clear_screen();
    mutex_init();

    put_str("EDF RTOS SCHEDULER (DPIP ENABLED)\n");
    put_str("TICK_PERIOD = "); put_dec(TICK_PERIOD); put_str(" counts\n");

#if TEST_MODE == 1
    /* [확인 1 / TC-01] 과제 2 집합 A (U = 0.7681): RM에서 틱 89 miss -> EDF에서 3주기(267틱) 무결성 */
    put_str("MODE 1: SET A (U=0.7681)\n");
    create_task(task_body, 89, TICK_PERIOD * 18);
    create_task(task_body, 75, TICK_PERIOD * 14);
    create_task(task_body, 63, TICK_PERIOD * 12);
    create_task(task_body, 53, TICK_PERIOD * 10);
#elif TEST_MODE == 2
    /* [확인 2 / TC-02] 고이용률 비배수 집합 (U = 0.9800): 3주기(150틱) 이상 무결성 */
    put_str("MODE 2: HIGH-U NON-HARMONIC (U=0.9800)\n");
    create_task(task_body, 50, TICK_PERIOD * 12);
    create_task(task_body, 40, TICK_PERIOD * 10);
    create_task(task_body, 25, TICK_PERIOD * 6);
    create_task(task_body, 16, TICK_PERIOD * 4);
#else
    /* [추가 검증 / TC-03] Priority Inversion 발생 시나리오 및 DPIP 해결 검증 */
    put_str("MODE 3: PRIORITY INVERSION & DPIP VERIFICATION\n");
    create_task(task_cs_body, 80, TICK_PERIOD * 16); /* Task 1: Low (Mutex 0 사용) */
    create_task(task_body,    70, TICK_PERIOD * 4);  /* Task 2: Background */
    create_task(task_body,    25, TICK_PERIOD * 8);  /* Task 3: Medium (Mutex 미사용) */
    create_task(task_cs_body, 30, TICK_PERIOD * 4);  /* Task 4: High (Mutex 0 사용) */
#endif

    put_str("SCHEDULER START\n");
    start_scheduler();

    for (;;)
        ;
}
