/* pocsag.c — scan POCSAG résident (scanlist « POCSAG »), décodage 1200/512 bauds
 * + second mode décodage Mike (touche 6, indicateur "M" en haut).
 */

#ifdef ENABLE_POCSAG

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "driver/bk4819.h"
#include "driver/bk4819-regs.h"
#include "driver/gpio.h"
#include "driver/keyboard.h"
#include "driver/py25q16.h"
#include "driver/st7565.h"
#include "driver/system.h"
#include "driver/backlight.h"
#include "ui/helper.h"
#include "ui/main.h"
#include "ui/status.h"
#include "board.h"
#include "misc.h"
#include "radio.h"
#include "settings.h"
#include "scheduler.h"
#include "helper/battery.h"
#include "py32f0xx.h"

#include "app/pocsag.h"

extern char gListName[MR_CHANNELS_LIST][10];
extern void SETTINGS_FetchChannelName(char *s, const uint16_t channel);

/* ============================================================
 * Constantes POCSAG
 * ============================================================ */
#define BIAS_CODE      2048u
#define FS             9600u
#define CYC_PER_SAMPLE (48000000u / FS)

#define HOUSE_EVERY    192u

#define BUSY_MAX       19200u
#define SYNC_SLOT      8u
#define REFRESH_SLOTS  100u
#define REDRAW_ON      1u
#define REDRAW_FRAME   2u

#define REG_2B      0x2B
#define REG_73      0x73
#define REG_48      0x48
#define REG_67      0x67    /* RSSI */

#define NSL         3u
#define NSL_DUAL    (NSL * 2u)
#define STEP_1200   8192u
#define DUP_1200    128u
#define STEP_512    3495u
#define DUP_512     300u
#define PLL_SHIFT   3
#define DIRTY_WORDS 1u

#define BAUD_1200   1200u
#define BAUD_512    512u

#define SYNC        0x7CD215D8u
#define IDLE        0x7A89C197u
#define GEN         0x769u
#define SYNC_ERR    3u
#define BATCH_WORDS 16u
#define HUNT        0xFFu
#define FUNC_NUMERIC 0u
#define AUTO_MIN_ALPHA   6u
#define AUTO_MIN_LETTERS 4u
#define AUTO_MARGIN      9
#define MSG_MAX     254u
#define GAP         0x7Fu
#define BAD_RUN     10u

#define POCSAG_MIN_MSG_LEN  10u

/* Anti-doublon (mode standard) */
#define SEEN_SLOTS   16u
#define REPEAT_S     600u

/* Noms de capcodes (mode standard) */
#define POCSAG_NAMES    16u
#define POCSAG_NAME_MAX 12u

/* Page longue (mode standard) */
#define PART_TEXT       64u
#define PAGE_FLAG_LONG  4u

static const char NUMERIC[16] = {'0','1','2','3','4','5','6','7','8','9','*','U',' ','-',')','('};
static const char ALPHA[128] = {
    /* 0x00-0x0F */ '@','A','B','C','D','E','F','G','H','I','J','K','L','M','N','O',
    /* 0x10-0x1F */ 'P','Q','R','S','T','U','V','W','X','Y','Z','[','\\',']','^','_',
    /* 0x20-0x2F */ ' ','!','"','#','$','%','&',0x27,'(',')','*','+',',','-','.','/',
    /* 0x30-0x3F */ '0','1','2','3','4','5','6','7','8','9',':',';','<','=','>','?',
    /* 0x40-0x4F */ '@','a','b','c','d','e','f','g','h','i','j','k','l','m','n','o',
    /* 0x50-0x5F */ 'p','q','r','s','t','u','v','w','x','y','z','{','|','}','~',0x7F,
    /* 0x60-0x6F */ 0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,
    /* 0x70-0x7F */ 0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F
};

/* ============================================================
 * Stockage flash (0x012000–0x017FFF, 24 576 o, 6 secteurs de 4 Ko)
 * ============================================================ */
#define POCSAG_FLASH_BASE        0x012000u
#define POCSAG_FLASH_END         0x018000u

#define MAX_MSGS                 200u

#define POCSAG_META_FLASH_ADDR   (POCSAG_FLASH_BASE)
#define POCSAG_META_SIZE         16u
#define POCSAG_PAGES_FLASH_ADDR  (POCSAG_META_FLASH_ADDR + POCSAG_META_SIZE)

#define POCSAG_NAMES_FLASH_ADDR  (POCSAG_FLASH_END - 0x1000u)
#define POCSAG_NAMES_MAGIC       0x4E414D45u

/* Layout texte */
#define CAPS_END        127u
#define ROW_CHARS       18u
#define CW_COMPACT      14u
#define ROWS            6u

/* Touches */
#define KEY_REPEAT_DELAY_MS   320u
#define KEY_REPEAT_PERIOD_MS   85u
#define KEY_DEBOUNCE_MAX_MS    40u

/* LED */
#define LED_ON_SCAN_MS        200u
#define LED_PERIOD_SCAN_MS    1000u
#define LED_ON_UNREAD_MS       100u
#define LED_PERIOD_UNREAD_MS   300u

/* ============================================================
 * Paramètres du scan
 * ============================================================ */
#define POCSAG_LIST_NAME    "POCSAG"
#define POCSAG_MAX_CHANNELS 30u

#define POCSAG_SETTLE_MS       12u
#define POCSAG_DWELL_MIN_MS     40u
#define POCSAG_DWELL_MAX_MS    100u

#define POCSAG_RSSI_SKIP_MARGIN   6u
#define POCSAG_RSSI_CAL_CHANNELS 16u

#define POCSAG_LOCK_GOOD    24u
#define POCSAG_LOCK_RATIO   4u
#define POCSAG_SYNC_WAIT_MS 1500u
#define POCSAG_END_MS       300u
#define POCSAG_MAX_RX_MS    10000u /* full 254-character page at 512 baud */

#define MS_SAMPLES(ms)  ((uint32_t)(ms) * (FS / 1000u))

/* ============================================================
 * Structures
 * ============================================================ */

typedef struct {
    uint32_t ric;
    uint32_t freq;
    uint16_t offset;
    uint16_t len;
    uint8_t  flags;
    uint8_t  _pad[3];
} page_t;

#define PAGE_FLAG_FUNC(f)    ((uint8_t)((f) & 3u))
#define PAGE_FLAG_ALPHA(a)   ((uint8_t)(((a) & 1u) << 2))
#define PAGE_FLAG_BAUD(b)    ((uint8_t)(((b) & 1u) << 3))
#define PAGE_FLAG_LONG_PG(l) ((uint8_t)(((l) & 1u) << PAGE_FLAG_LONG))

#define PAGE_GET_FUNC(p)     ((unsigned)((p)->flags & 3u))
#define PAGE_GET_ALPHA(p)    ((unsigned)(((p)->flags >> 2) & 1u))
#define PAGE_GET_BAUD(p)     ((unsigned)(((p)->flags >> 3) & 1u))
#define PAGE_GET_LONG(p)     ((unsigned)(((p)->flags >> PAGE_FLAG_LONG) & 1u))

static inline void page_set_func(page_t *p, unsigned f) {
    p->flags = (uint8_t)((p->flags & ~3u) | PAGE_FLAG_FUNC(f));
}
static inline void page_set_alpha(page_t *p, unsigned a) {
    p->flags = (uint8_t)((p->flags & ~(1u << 2)) | PAGE_FLAG_ALPHA(a));
}
static inline void page_set_baud(page_t *p, unsigned b) {
    p->flags = (uint8_t)((p->flags & ~(1u << 3)) | PAGE_FLAG_BAUD(b));
}
static inline void page_set_long(page_t *p, unsigned l) {
    p->flags = (uint8_t)((p->flags & ~(1u << PAGE_FLAG_LONG)) | PAGE_FLAG_LONG_PG(l));
}

typedef struct {
    int32_t  amp;
    int32_t  rprev, phase;
    uint32_t sr;
    uint32_t inv;
    uint32_t ric;
    uint32_t at;
    uint16_t len;
    uint8_t  num;
    uint8_t  dirty;
    uint8_t  nb;
    uint8_t  word;
    uint8_t  has;
    uint8_t  func;
    uint8_t  alpha;
    uint16_t alen;
    uint8_t  aacc, ana, ataint, actrl;
    uint8_t  acc, na;
    uint8_t  taint;
    uint8_t  badrun;
    uint8_t  excuse;
    uint16_t ok;
    uint16_t nFixed;
    uint16_t nBad;
    uint16_t step;
    uint16_t dup;
    uint8_t  live;
    uint16_t nlen;
    char     *text;
    char     *atext;
    char     *ntext;
} sl_t;

typedef struct {
    uint32_t magic;
    uint32_t crc;
    uint16_t pool_head;
    uint16_t count;
    uint16_t head;
    uint16_t _pad;
} pocsag_hdr_t;

_Static_assert(sizeof(pocsag_hdr_t) == 16u, "hdr doit faire 16 octets");
_Static_assert(sizeof(page_t) == 16u, "page_t doit faire 16 octets");

#define POCSAG_META_MAGIC  0x504F4353u

#define POCSAG_POOL_FLASH_ADDR  (POCSAG_PAGES_FLASH_ADDR + MAX_MSGS * (uint32_t)sizeof(page_t))
#define POCSAG_POOL_SIZE        (POCSAG_NAMES_FLASH_ADDR - POCSAG_POOL_FLASH_ADDR)

_Static_assert(POCSAG_POOL_FLASH_ADDR < POCSAG_NAMES_FLASH_ADDR,
               "le pool froid doit être non vide");
_Static_assert(POCSAG_POOL_SIZE < 65536u,
               "offset pool en uint16_t : pool < 64 Ko");

typedef struct {
    uint32_t capcode;
    char     name[POCSAG_NAME_MAX];
} pocsag_name_t;

_Static_assert(sizeof(pocsag_name_t) == 16u, "pocsag_name_t doit faire 16 octets");

typedef struct {
    uint32_t hash;
    uint32_t at;
} seen_t;

/* ============================================================
 * État global & pool mutualisé des slicers
 *
 * Disposition de s_slPool[8][MSG_MAX] + s_buf[MSG_MAX] (9 × 254 o = 2 286 o
 * au lieu de 15 × 254 o = 3 810 o) :
 * - Mode standard (6 slicers) :
 *     slicer k (0..5) : text = s_slPool[k], atext = s_slPool[6 + (k / NSL)]
 * - Mode Mike (3 slicers) :
 *     slicer 0 : text = s_slPool[0], atext = s_slPool[3], ntext = s_slPool[6]
 *     slicer 1 : text = s_slPool[1], atext = s_slPool[4], ntext = s_slPool[7]
 *     slicer 2 : text = s_slPool[2], atext = s_slPool[5], ntext = s_buf
 *   (s_buf n'est utilisé que dans storeNewPage/closePage après copie de ntext)
 * ============================================================ */
static sl_t          g_sl[NSL_DUAL];
static char          s_slPool[8][MSG_MAX];
static char          s_buf[MSG_MAX];

static pocsag_hdr_t  g_hdr;
static bool          g_hdr_dirty;

static page_t        g_cur_page;
static bool          g_cur_valid;

static seen_t        g_seen[SEEN_SLOTS];
static pocsag_name_t g_names[POCSAG_NAMES];
static bool          g_names_dirty;
static uint32_t      g_capFilter;

static uint32_t      g_chanFreq[POCSAG_MAX_CHANNELS];
static uint16_t      g_chanCount;

struct {
    uint8_t  prevKey, redraw;
    uint8_t  repKey;
    uint32_t repNext;
    uint32_t invalidAt;
    bool     keyDown;
    bool     running;
    uint16_t cur;
    uint8_t  cw;
    uint8_t  showNames;
    uint8_t  refresh;
    uint8_t  top, lim;
    uint16_t nOk;
    uint8_t  led;
    bool     rxLocked;
    bool     rxLed;
    bool     inListen; /* defer UI work while sampling */
    uint16_t nSync;
    uint16_t busyFor;
    uint32_t n;
    uint32_t current_freq;
    uint16_t nCh, nHits;
    uint16_t lastGood, lastBad, lastQ;
    uint16_t nWords;
    uint8_t  battOk;
    uint16_t baud;
    uint16_t lastRssi;
    uint8_t  rssiFloor;
    uint16_t rssiCalCount;
    bool     rssiFloorSet;
    bool     hasUnread;
    uint32_t ledNextMs;
    bool     audioOn;
    bool     audioActive;
    bool     showScan;
    bool     filterOn;
    bool     mikeMode;    /* touche 6 : false = standard, true = Mike */
    sl_t     *sl;
    uint32_t msgChMask;
} g = {
    .cw = 0, .showNames = 1, .baud = BAUD_1200,
    .showScan = true, .filterOn = true, .mikeMode = false
};

volatile bool g_pocsagScanStop = false;

/* ============================================================
 * Helpers communs
 * ============================================================ */
static void *pocsag_memset(void *d, int c, size_t n) {
    uint8_t *p = d; while (n) p[--n] = (uint8_t)c; return d;
}
static void *pocsag_memcpy(void *d, const void *s, size_t n) {
    uint8_t *p = d; const uint8_t *q = s;
    while (n) { --n; p[n] = q[n]; } return d;
}
static bool pocsag_is_alnum(unsigned char c) {
    return ((c | 32u) - 'a') < 26u || (c - '0') < 10u;
}
static inline uint32_t pocsag_ticks_ms(void) {
    return gGlobalSysTickCounter * 10u;
}
static bool pocsag_freq_valid(uint32_t f) {
    return f >= 1400000u && f <= 116000000u;
}
static uint16_t pocsag_read_rssi(void) {
    return (uint16_t)(BK4819_ReadRegister((BK4819_REGISTER_t)REG_67) & 0x01FFu);
}

static void printFreq(char *s, uint32_t f) {
    sprintf(s, "%u.%05u", (unsigned)(f / 100000u), (unsigned)(f % 100000u));
}

void RemoveTrailZeros(char *s) {
    char *decimal = strchr(s, '.');
    if (decimal == NULL) return;
    char *end = s + strlen(s);
    while (end > decimal + 1 && end[-1] == '0') *--end = '\0';
    if (end > decimal && end[-1] == '.') *--end = '\0';
}

/* ============================================================
 * Anti-doublon & noms capcodes (mode standard)
 * ============================================================ */
static uint32_t pocsag_page_hash(uint32_t ric, unsigned func, const char *t, unsigned n) {
    uint32_t h = 0x811C9DC5u;
    for (unsigned s = 0; s < 4u; s++)
        h = (h ^ ((ric >> (s * 8u)) & 0xFFu)) * 0x01000193u;
    h = (h ^ (func & 0xFFu)) * 0x01000193u;
    for (unsigned i = 0; i < n; i++)
        h = (h ^ (uint8_t)t[i]) * 0x01000193u;
    return h | 1u;
}

static bool pocsag_page_repeat(uint32_t hash) {
    const uint32_t now_s = pocsag_ticks_ms() / 1000u;
    for (unsigned i = 0; i < SEEN_SLOTS; i++) {
        if (g_seen[i].hash == hash &&
            (uint32_t)(now_s - g_seen[i].at) <= REPEAT_S)
            return true;
    }
    unsigned oldest = 0, oldest_dt = 0;
    bool found = false;
    for (unsigned i = 0; i < SEEN_SLOTS; i++) {
        if (g_seen[i].hash == 0) { oldest = i; found = true; break; }
        uint32_t dt = (uint32_t)(now_s - g_seen[i].at);
        if (!found || dt > oldest_dt) { oldest_dt = dt; oldest = i; found = true; }
    }
    g_seen[oldest].hash = hash;
    g_seen[oldest].at   = now_s;
    return false;
}

static const char *pocsag_name_of(uint32_t capcode) {
    if (capcode == 0u) return NULL;
    for (unsigned i = 0; i < POCSAG_NAMES; i++) {
        if (g_names[i].capcode == capcode) return g_names[i].name;
    }
    return NULL;
}

static void pocsag_names_load(void) {
    uint32_t magic = 0;
    PY25Q16_ReadBuffer(POCSAG_NAMES_FLASH_ADDR, &magic, sizeof(magic));
    if (magic != POCSAG_NAMES_MAGIC) {
        pocsag_memset(g_names, 0, sizeof(g_names));
        g_names_dirty = true;
        return;
    }
    for (unsigned i = 0; i < POCSAG_NAMES; i++) {
        PY25Q16_ReadBuffer(POCSAG_NAMES_FLASH_ADDR + sizeof(uint32_t) +
                           i * sizeof(pocsag_name_t),
                           &g_names[i], sizeof(pocsag_name_t));
        g_names[i].name[POCSAG_NAME_MAX - 1] = '\0';
        if (g_names[i].capcode == 0u || g_names[i].capcode > 2097151u)
            pocsag_memset(&g_names[i], 0, sizeof(pocsag_name_t));
    }
    g_names_dirty = false;
}

static void pocsag_names_flush(void) {
    if (!g_names_dirty) return;
    uint32_t magic = POCSAG_NAMES_MAGIC;
    PY25Q16_SectorErase(POCSAG_NAMES_FLASH_ADDR);
    PY25Q16_WriteBuffer(POCSAG_NAMES_FLASH_ADDR, &magic, sizeof(magic), false);
    for (unsigned i = 0; i < POCSAG_NAMES; i++) {
        PY25Q16_WriteBuffer(POCSAG_NAMES_FLASH_ADDR + sizeof(uint32_t) +
                            i * sizeof(pocsag_name_t),
                            &g_names[i], sizeof(pocsag_name_t), false);
    }
    g_names_dirty = false;
}

/* ============================================================
 * Accès flash : en-tête, pages et pool froid
 * ============================================================ */
static uint32_t pocsag_hdr_crc(const pocsag_hdr_t *h) {
    uint32_t c = 0xA5A5A5A5u;
    c ^= (uint32_t)h->pool_head << 16;
    c ^= (uint32_t)h->count;
    c ^= (uint32_t)h->head << 8;
    return c;
}

static void pocsag_hdr_flush(void) {
    if (!g_hdr_dirty) return;
    g_hdr.magic = POCSAG_META_MAGIC;
    g_hdr.crc   = pocsag_hdr_crc(&g_hdr);
    PY25Q16_WriteBuffer(POCSAG_META_FLASH_ADDR, &g_hdr, sizeof(g_hdr), false);
    g_hdr_dirty = false;
}

static void pocsag_hdr_load(void) {
    PY25Q16_ReadBuffer(POCSAG_META_FLASH_ADDR, &g_hdr, sizeof(g_hdr));
    if (g_hdr.magic != POCSAG_META_MAGIC || g_hdr.count > MAX_MSGS ||
        g_hdr.crc != pocsag_hdr_crc(&g_hdr)) {
        pocsag_memset(&g_hdr, 0, sizeof(g_hdr));
        g_hdr.magic = POCSAG_META_MAGIC;
        g_hdr_dirty = true;
    } else {
        g_hdr_dirty = false;
    }
    g_cur_valid = false;
}

static uint16_t pocsag_phys(unsigned k) {
    return (uint16_t)((g_hdr.head + k) % MAX_MSGS);
}

static void pocsag_page_load(unsigned k, page_t *p) {
    uint16_t phys = pocsag_phys(k);
    PY25Q16_ReadBuffer(POCSAG_PAGES_FLASH_ADDR + (uint32_t)phys * sizeof(page_t),
                       p, sizeof(page_t));
    if (p->len > MSG_MAX) p->len = MSG_MAX;
}

static void pocsag_page_store_phys(uint16_t phys, const page_t *p) {
    PY25Q16_WriteBuffer(POCSAG_PAGES_FLASH_ADDR + (uint32_t)phys * sizeof(page_t),
                        p, sizeof(page_t), false);
}

static void pocsag_cur_load(void) {
    if (g_cur_valid || !g_hdr.count) return;
    if (g.cur >= g_hdr.count) g.cur = g_hdr.count - 1u;
    pocsag_page_load(g.cur, &g_cur_page);
    g_cur_valid = true;
}

static void pocsag_pool_io(uint16_t off, char *buf, unsigned n, bool write) {
    while (n) {
        unsigned chunk = n;
        if ((uint32_t)off + chunk > POCSAG_POOL_SIZE)
            chunk = (unsigned)(POCSAG_POOL_SIZE - off);
        if (write)
            PY25Q16_WriteBuffer(POCSAG_POOL_FLASH_ADDR + off, buf, chunk, false);
        else
            PY25Q16_ReadBuffer(POCSAG_POOL_FLASH_ADDR + off, buf, chunk);
        buf += chunk;
        off = 0;
        n -= chunk;
    }
}

static inline void pocsag_pool_read(uint16_t off, char *dst, unsigned n) {
    pocsag_pool_io(off, dst, n, false);
}

static inline void pocsag_pool_write(uint16_t off, const char *src, unsigned n) {
    pocsag_pool_io(off, (char *)src, n, true);
}

static uint16_t pocsag_pool_alloc(unsigned n) {
    if (n > POCSAG_POOL_SIZE) n = POCSAG_POOL_SIZE;
    if ((uint32_t)g_hdr.pool_head + n > POCSAG_POOL_SIZE)
        g_hdr.pool_head = 0;
    uint16_t off = g_hdr.pool_head;
    g_hdr.pool_head = (uint16_t)((off + n) % POCSAG_POOL_SIZE);
    return off;
}

static void pocsag_flash_wipe(void) {
    if (g.mikeMode) {
        for (uint32_t a = POCSAG_FLASH_BASE; a < POCSAG_FLASH_END; a += SECTOR_SIZE)
            PY25Q16_SectorErase(a);
    }
    pocsag_memset(&g_hdr, 0, sizeof(g_hdr));
    g_hdr.magic = POCSAG_META_MAGIC;
    g_hdr_dirty = true;
    pocsag_hdr_flush();
    g.cur = 0;
    g_cur_valid = false;
    pocsag_memset(g_seen, 0, sizeof(g_seen));
}

/* ============================================================
 * Capture audio PA4 & compteur 48 MHz
 * ============================================================ */
#define APP_AFC_ADC_CH_PA4  4u
#define APP_AFC_SMP4_POS    12u
#define APP_AFC_SMP8_POS    24u
#define APP_AFC_DAC_BIAS    ((1u << 0) | (1u << 1) | (1u << 2) | (7u << 3))
#define APP_AFC_BIAS_CODE   2048u

static struct {
    uint32_t moder, rcc, dac, dhr, sqr3, smpr3;
    bool     open;
} g_afc;

static void pocsag_afc_select_pa4(void) {
    ADC1->SMPR3 = (g_afc.smpr3 & ~(7u << APP_AFC_SMP4_POS)) |
                  (((g_afc.smpr3 >> APP_AFC_SMP8_POS) & 7u) << APP_AFC_SMP4_POS);
    ADC1->SQR3  = (g_afc.sqr3 & ~0x1Fu) | APP_AFC_ADC_CH_PA4;
}
static void pocsag_afc_select_battery(void) {
    ADC1->SQR3  = g_afc.sqr3;
    ADC1->SMPR3 = g_afc.smpr3;
}
static void pocsag_af_capture_open(void) {
    if (g_afc.open) return;
    g_afc.moder = GPIOA->MODER;
    g_afc.rcc   = RCC->APBENR1;
    g_afc.dac   = DAC1->CR;
    g_afc.dhr   = DAC1->DHR12R1;
    g_afc.sqr3  = ADC1->SQR3;
    g_afc.smpr3 = ADC1->SMPR3;
    g_afc.open  = true;
    GPIOA->MODER  = g_afc.moder | (3u << 8);
    RCC->APBENR1  = g_afc.rcc | RCC_APBENR1_DACEN;
    DAC1->CR      = APP_AFC_DAC_BIAS;
    DAC1->DHR12R1 = APP_AFC_BIAS_CODE;
    DAC1->SWTRIGR = 1u;
    pocsag_afc_select_pa4();
}
static uint16_t pocsag_af_capture_sample(void) {
    ADC1->CR2 |= ADC_CR2_SWSTART | ADC_CR2_EXTTRIG;
    for (uint16_t n = 0; !(ADC1->SR & ADC_SR_EOC) && n < 2000u; n++) {}
    return (uint16_t)(ADC1->DR & 0x0FFFu);
}
static void pocsag_af_capture_close(void) {
    if (!g_afc.open) return;
    g_afc.open = false;
    pocsag_afc_select_battery();
    DAC1->CR      = g_afc.dac;
    DAC1->DHR12R1 = g_afc.dhr;
    RCC->APBENR1  = g_afc.rcc;
    GPIOA->MODER  = g_afc.moder;
}
static bool pocsag_afc_yield_adc(void) {
    if (!g_afc.open) return false;
    pocsag_afc_select_battery();
    return true;
}
static void pocsag_afc_resume_adc(void) { pocsag_afc_select_pa4(); }

#define APP_CYC_HZ                 48000000u
#define APP_CYC_DIAGNOSTIC_WRAP_S  10u
#define APP_CYC_DIAGNOSTIC_START \
    (0u - APP_CYC_HZ * APP_CYC_DIAGNOSTIC_WRAP_S)
static uint32_t g_cyc_base;

static uint32_t pocsag_cycles_raw(void) {
    uint32_t tick, val;
    do {
        tick = gGlobalSysTickCounter;
        val  = SysTick->VAL;
    } while (tick != gGlobalSysTickCounter);
    if (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) {
        val = SysTick->VAL;
        tick++;
    }
    return tick * (SysTick->LOAD + 1u) + (SysTick->LOAD - val);
}
static uint32_t pocsag_cycles_48mhz(void) {
    return pocsag_cycles_raw() + g_cyc_base;
}

/* ============================================================
 * Scan & canaux
 * ============================================================ */
static uint32_t pocsag_channel_freq(uint16_t ch) {
    uint32_t freq = 0;
    PY25Q16_ReadBuffer(ADRESS_CHANNELS + (uint32_t)ch * 16, &freq, sizeof(freq));
    if (freq == 0xFFFFFFFFu || !pocsag_freq_valid(freq)) return 0u;
    return freq;
}

static bool pocsag_name_match(const char *n, const char *name) {
    uint8_t k = 0;
    while (name[k] != '\0') {
        if (k >= 10) return false;
        if (n[k] != name[k]) return false;
        k++;
    }
    for (uint8_t j = k; j < 10; j++) {
        char c = n[j];
        if (c != ' ' && c != '\0' && (uint8_t)c != 0xFF) return false;
    }
    return true;
}

static int8_t pocsag_find_scanlist(const char *name) {
    for (uint8_t i = 0; i < MR_CHANNELS_LIST; i++)
        if (pocsag_name_match(gListName[i], name)) return (int8_t)i;
    return -1;
}

static bool pocsag_channel_in_list(uint16_t ch, int8_t listIdx) {
    ChannelAttributes_t att;
    MR_LoadChannelAttributesFromFlash(ch, &att);
    return (int8_t)(att.scanlist - 1) == listIdx;
}

static uint16_t pocsag_load_channels(int8_t listIdx, bool *truncated) {
    g_chanCount = 0;
    if (truncated) *truncated = false;
    for (uint16_t ch = MR_CHANNEL_FIRST; ch <= MR_CHANNEL_LAST; ch++) {
        uint32_t freq = pocsag_channel_freq(ch);
        if (freq && pocsag_channel_in_list(ch, listIdx)) {
            if (g_chanCount >= POCSAG_MAX_CHANNELS) {
                if (truncated) *truncated = true;
                break;
            }
            g_chanFreq[g_chanCount++] = freq;
        }
    }
    return g_chanCount;
}

static uint32_t pocsag_channel_freq_at(int8_t listIdx, uint16_t idx) {
    if (g.mikeMode) {
        uint16_t n = 0;
        for (uint16_t ch = MR_CHANNEL_FIRST; ch <= MR_CHANNEL_LAST; ch++) {
            uint32_t freq = pocsag_channel_freq(ch);
            if (freq && pocsag_channel_in_list(ch, listIdx)) {
                if (n == idx) return freq;
                n++;
            }
        }
        return 0;
    }
    (void)listIdx;
    return (idx < g_chanCount) ? g_chanFreq[idx] : 0u;
}

static uint8_t LookupChannelModulation(uint16_t ch) {
    uint8_t tmp;
    uint8_t data[8];
    uint32_t address = (uint32_t)ADRESS_CHANNELS + ((uint32_t)ch * 16U) + 8U;

    PY25Q16_ReadBuffer(address, data, sizeof(data));

    tmp = data[3] >> 4;
#ifdef MODULATION_UKNOWN
    if (tmp >= MODULATION_UKNOWN)
        tmp = MODULATION_FM;
#endif

    uint8_t channelBandwidth;
    if (data[4] == 0xFFu) {
        channelBandwidth = BK4819_FILTER_BW_WIDE;
    } else {
        const uint8_t d4 = data[4];
        channelBandwidth = (uint8_t)!!((d4 >> 1) & 1u);
        if (channelBandwidth != BK4819_FILTER_BW_WIDE)
            channelBandwidth = (uint8_t)(((d4 >> 5) & 3u) + 1u);
    }
    (void)channelBandwidth;

    tmp = data[6];
#ifdef STEP_N_ELEM
    if (tmp >= STEP_N_ELEM)
        tmp = STEP_12_5kHz;
#endif
    (void)tmp;

    return (uint8_t)(data[3] >> 4);
}

static uint8_t pocsag_channel_mod_at(int8_t listIdx, uint16_t idx) {
    uint16_t n = 0;
    for (uint16_t ch = MR_CHANNEL_FIRST; ch <= MR_CHANNEL_LAST; ch++) {
        uint32_t freq = pocsag_channel_freq(ch);
        if (freq && pocsag_channel_in_list(ch, listIdx)) {
            if (n == idx) return LookupChannelModulation(ch);
            n++;
        }
    }
    return MODULATION_FM;
}

/* ============================================================
 * Décodage BCH & slicers communs
 * ============================================================ */
static unsigned ones(uint32_t v) {
    unsigned n = 0;
    for (; v; v &= v - 1u) n++;
    return n;
}

static uint32_t syndrome(uint32_t cw) {
    uint32_t r = cw >> 1;
    for (unsigned i = 30; i >= 10u; i--)
        if (r & (1u << i)) r ^= GEN << (i - 10u);
    return r;
}

static unsigned fix(uint32_t *pcw) {
    uint32_t cw = *pcw, s = syndrome(cw);
    unsigned q = 1;
    if (s) {
        uint32_t t = 1;
        unsigned i = 1;
        while (t != s) {
            t <<= 1;
            if (t & 0x400u) t ^= GEN;
            if (++i > 31u) return 0;
        }
        cw ^= 1u << i;
        q = 2;
    }
    if (ones(cw) & 1u) {
        if (s) return 0;
        cw ^= 1u;
        q = 2;
    }
    *pcw = cw;
    return q;
}

static void addc(sl_t *m, unsigned ch) {
    if (m->len < MSG_MAX) m->text[m->len++] = (char)ch;
}
static void adda(sl_t *m, unsigned ch) {
    if (m->alen < MSG_MAX) m->atext[m->alen++] = (char)ch;
}
static void addn(sl_t *m, unsigned ch) {
    if (m->nlen < MSG_MAX) m->ntext[m->nlen++] = (char)ch;
}

static void pocsag_reset_slicer_common(sl_t *m, uint8_t idx, uint8_t num, uint16_t baud) {
    pocsag_memset(m, 0, sizeof(*m));
    m->num  = num;
    m->word = HUNT;
    m->step = (baud == BAUD_512) ? STEP_512 : STEP_1200;
    m->dup  = (baud == BAUD_512) ? DUP_512  : DUP_1200;
    m->text = s_slPool[idx];
    if (g.mikeMode) {
        m->atext = s_slPool[NSL + idx];
        m->ntext = (idx < 2u) ? s_slPool[6u + idx] : s_buf;
    } else {
        m->atext = s_slPool[6u + (idx / NSL)];
        m->ntext = NULL;
    }
}

/* ============================================================
 * Décodage — Mode Mike (pocsag_mike1337.c)
 * ============================================================ */
static int mikeScoreText(const char *text, unsigned len, bool isAlpha) {
    if (len == 0) return -1000;

    int score = 0;
    unsigned letters = 0, spaces = 0, words = 0, run = 0, gaps = 0;

    for (unsigned i = 0; i < len; i++) {
        unsigned ch = (uint8_t)text[i];
        if (ch == GAP) { gaps++; continue; }

        if (isAlpha) {
            if ((ch | 32u) - 'a' < 26u) { score += 3; letters++; run++; continue; }
            if (run >= 2u) words++;
            run = 0;
            if (ch == ' ') { score++; spaces++; }
            else if (ch >= 32 && ch < 127) { score += 1; }
            else { score -= 5; }
        } else {
            if (ch - '0' < 10u) score += 1;
            else if (ch == '*' || ch == 'U' || ch == ' ' || ch == '-' || ch == ')' || ch == '(') score += 1;
            else score -= 3;
        }
    }
    if (run >= 2u) words++;
    if (gaps * 2 > len) score -= 50;

    if (isAlpha) {
        if (letters >= 3 && spaces >= 1 && words >= 1) score += 20;
        if (letters * 2 >= (int)len && letters >= 2) score += 15;
    }
    return score;
}

static void mikeSelectBestDecoding(sl_t *m) {
    if (m->func != FUNC_NUMERIC) return;
    if (m->alen == 0) {
        m->alpha = 0;
        pocsag_memcpy(m->text, m->ntext, m->nlen);
        m->len = m->nlen;
        return;
    }

    unsigned alphaInvalid = 0, alphaLetters = 0;
    for (unsigned i = 0; i < m->alen; i++) {
        unsigned ch = (uint8_t)m->atext[i];
        if (ch == GAP || ch < 32 || ch >= 127) alphaInvalid++;
        if ((ch | 32u) - 'a' < 26u) alphaLetters++;
    }

    unsigned alphaSpaces = 0, alphaWords = 0, alphaRun = 0;
    for (unsigned i = 0; i < m->alen; i++) {
        unsigned ch = (uint8_t)m->atext[i];
        if (ch == GAP) continue;
        char c = (char)ch;
        if (c == ' ') {
            alphaSpaces++;
            if (alphaRun >= 2u) alphaWords++;
            alphaRun = 0;
        } else if (c >= 32 && c < 127 && ((c | 32u) - 'a') >= 26u) {
            alphaRun = 0;
        } else if (c >= 32 && c < 127) {
            alphaRun++;
        }
    }
    if (alphaRun >= 2u) alphaWords++;

    int alphaScore = mikeScoreText(m->atext, m->alen, true);
    int numericScore = mikeScoreText(m->ntext, m->nlen, false);

    bool alphaValid = (m->alen > m->nlen * 0.5);
    bool hasAlphaStructure = (alphaLetters >= 2 && alphaSpaces >= 1 && alphaWords >= 1);
    bool hasManyLetters = (alphaLetters > m->alen * 0.2 && alphaLetters >= 2);

    bool numericHasAlphaChars = false;
    for (unsigned i = 0; i < m->nlen && !numericHasAlphaChars; i++) {
        char c = m->ntext[i];
        if (c == 'U' || c == 'u' || c == '*') numericHasAlphaChars = true;
    }

    if ((alphaScore > numericScore && alphaValid) ||
        hasAlphaStructure ||
        (hasManyLetters && alphaInvalid * 2 < m->alen) ||
        (m->nBad == 0 && m->nFixed <= 2 && alphaLetters >= 1) ||
        (alphaLetters >= 2 && numericHasAlphaChars)) {
        m->alpha = 1;
        pocsag_memcpy(m->text, m->atext, m->alen);
        m->len = m->alen;
    } else {
        m->alpha = 0;
        pocsag_memcpy(m->text, m->ntext, m->nlen);
        m->len = m->nlen;
    }
}

/* ============================================================
 * Décodage — Mode Standard (pocsag.c)
 * ============================================================ */
static bool preferAlpha(const sl_t *m, unsigned nn) {
    if (m->func != FUNC_NUMERIC || m->alen < AUTO_MIN_ALPHA) return false;
    int score = -(int)m->actrl * 8, letters = 0;
    unsigned spaces = 0, words = 0, run = 0;
    for (unsigned i = 0; i < m->alen; i++) {
        unsigned ch = (uint8_t)m->atext[i];
        if (ch == GAP) continue;
        if ((ch | 32u) - 'a' < 26u) { score += 3; letters++; run++; continue; }
        if (run >= 2u) words++;
        run = 0;
        if (ch == ' ') { score++; spaces++; }
        else return false;
    }
    if (run >= 2u) words++;
    for (unsigned i = 0; i < nn; i++) {
        unsigned ch = (uint8_t)m->text[i];
        if (ch == GAP) continue;
        if (ch - '0' < 10u) score -= 2;
        else if (ch == ' ' || ch == '-') score--;
        else score += 4;
    }
    return (unsigned)letters >= AUTO_MIN_LETTERS && spaces >= 2u && words >= 3u &&
           (unsigned)letters * 3u >= m->alen * 2u && score >= AUTO_MARGIN;
}

static void storeNewPage(const sl_t *m, const uint8_t *t, unsigned n, uint8_t lost) {
    unsigned msg_len = (g.mikeMode && n == 0) ? 1u : n;
    uint16_t current_offset = pocsag_pool_alloc(msg_len);

    if (g.mikeMode && n == 0) {
        s_buf[0] = (char)(lost ? '?' : ' ');
        pocsag_pool_write(current_offset, s_buf, 1u);
    } else {
        for (unsigned i = 0; i < n; i++)
            s_buf[i] = ((uint8_t)t[i] == GAP) ? '?' : (char)t[i];
        pocsag_pool_write(current_offset, s_buf, n);
    }

    g_hdr.head = (uint16_t)((g_hdr.head + MAX_MSGS - 1u) % MAX_MSGS);
    if (g_hdr.count < MAX_MSGS) g_hdr.count++;

    page_t p;
    p.ric = m->ric;
    p.freq = g.current_freq;
    p.offset = current_offset;
    p.len = (uint16_t)n;
    p.flags = 0;
    p._pad[0] = p._pad[1] = p._pad[2] = 0;
    page_set_func(&p, m->func);
    page_set_alpha(&p, m->alpha);
    page_set_baud(&p, (g.baud == BAUD_512) ? 1u : 0u);
    if (!g.mikeMode)
        page_set_long(&p, (n > PART_TEXT) ? 1u : 0u);
    pocsag_page_store_phys(g_hdr.head, &p);

    g.nOk++;
    g.cur = 0;
    g.top = 0;
    g_cur_valid = false;
    g.hasUnread = true;
    g_hdr_dirty = true;
    pocsag_hdr_flush();
}

static void mergeWithFlash(uint16_t old_off, unsigned old_len, unsigned new_len, unsigned out_len) {
    char chunk[32];
    unsigned pos = 0;
    while (pos < out_len && pos < old_len) {
        unsigned take = out_len - pos;
        if (take > old_len - pos) take = old_len - pos;
        if (take > sizeof(chunk)) take = sizeof(chunk);
        pocsag_pool_read((uint16_t)((old_off + pos) % POCSAG_POOL_SIZE), chunk, take);
        for (unsigned i = 0; i < take; i++) {
            unsigned idx = pos + i;
            if (chunk[i] != '?' && (uint8_t)chunk[i] != GAP) {
                if (g.mikeMode || idx >= new_len || s_buf[idx] == '?')
                    s_buf[idx] = chunk[i];
            }
        }
        pos += take;
    }
}

static void closePage(sl_t *m) {
    if (!m->has) return;
    m->has = 0;

    unsigned nn = m->len;
    while (nn && m->text[nn - 1u] == ' ') nn--;

    if (g.mikeMode) {
        if (m->func == FUNC_NUMERIC)
            mikeSelectBestDecoding(m);
        nn = m->len;
        while (nn && m->text[nn - 1u] == ' ') nn--;
        m->len = nn;
    } else {
        m->alpha = (uint8_t)preferAlpha(m, nn);
        if (m->alpha) {
            pocsag_memcpy(m->text, m->atext, m->alen);
            m->len = m->alen;
        }
    }

    const uint8_t *t = (const uint8_t *)m->text;
    unsigned n = m->len, gaps = 0;
    uint8_t lost = 0;
    while (n && (t[n - 1u] == GAP || (m->func == FUNC_NUMERIC && t[n - 1u] == ' '))) {
        lost |= (uint8_t)(t[--n] == GAP);
    }
    for (unsigned i = 0; i < n; i++) gaps += (t[i] == GAP);

    if (g.filterOn) {
        if (g.mikeMode) {
            if (!n || 2u * gaps > n || n < POCSAG_MIN_MSG_LEN) return;
            if (m->nBad + m->nFixed > 8u && m->nFixed * 2u > m->nBad + m->nFixed)
                return;
            unsigned letters = 0;
            for (unsigned i = 0; i < n; i++) {
                unsigned ch = (uint8_t)t[i];
                if (ch == GAP) continue;
                if ((ch | 32u) - 'a' < 26u) letters++;
            }
            if (letters == 0u && !m->alpha) return;
        } else {
            if (m->func == FUNC_NUMERIC && n > 0u && !m->alpha)
                return;
            bool named = (pocsag_name_of(m->ric) != NULL);
            bool filt  = (g_capFilter != 0u && m->ric == g_capFilter);
            if (n == 0u && !named && !filt)
                return;
            if (n > 0u && n < POCSAG_MIN_MSG_LEN) return;
            if (2u * gaps > n) return;
            if (m->nBad + m->nFixed > 16u && m->nFixed * 2u > m->nBad + m->nFixed)
                return;
            unsigned alnum = 0;
            for (unsigned i = 0; i < n; i++) {
                unsigned ch = (uint8_t)t[i];
                if (ch == GAP) continue;
                if (pocsag_is_alnum((unsigned char)ch)) alnum++;
            }
            if (n > 0u && alnum == 0u) return;
        }
    }

    if (!g.mikeMode) {
        uint32_t h = pocsag_page_hash(m->ric, m->func, m->text, n);
        if (pocsag_page_repeat(h)) return;
    }

    g.redraw |= REDRAW_FRAME;

    if (!g.mikeMode) {
        int8_t listIdx = pocsag_find_scanlist(POCSAG_LIST_NAME);
        if (listIdx >= 0) {
            for (uint16_t k = 0; k < g.nCh && k < 32u; k++) {
                if (pocsag_channel_freq_at(listIdx, k) == g.current_freq) {
                    g.msgChMask |= (1u << k);
                    break;
                }
            }
        }
    }

    unsigned maxMergeScan = g.mikeMode ? 2u : 8u;
    for (unsigned j = 0; j < g_hdr.count && j < maxMergeScan; j++) {
        page_t q;
        pocsag_page_load(j, &q);
        if (q.ric != m->ric || PAGE_GET_FUNC(&q) != m->func) continue;

        if (g.mikeMode) {
            for (unsigned i = 0; i < n; i++)
                s_buf[i] = ((uint8_t)t[i] == GAP) ? '?' : (char)t[i];

            if (PAGE_GET_ALPHA(&q) != m->alpha) {
                if (!m->alpha) return;
                page_set_alpha(&q, 1);
                q.len = (uint16_t)n;
                pocsag_pool_write(q.offset, s_buf, n);
                pocsag_page_store_phys(pocsag_phys(j), &q);
                g_hdr_dirty = true;
                pocsag_hdr_flush();
                if (j == 0) g_cur_valid = false;
                return;
            }

            mergeWithFlash(q.offset, q.len, n, n);
            pocsag_pool_write(q.offset, s_buf, n);
            if (n > q.len) q.len = (uint16_t)n;
            pocsag_page_store_phys(pocsag_phys(j), &q);
            g_hdr_dirty = true;
            pocsag_hdr_flush();
            if (j == 0) g_cur_valid = false;
            return;
        } else {
            unsigned out_len = (q.len > n) ? q.len : n;
            if (out_len > MSG_MAX) out_len = MSG_MAX;

            for (unsigned i = 0; i < out_len; i++)
                s_buf[i] = (i < n && (uint8_t)t[i] != GAP) ? (char)t[i] : '?';

            mergeWithFlash(q.offset, q.len, n, out_len);

            if (PAGE_GET_ALPHA(&q) != m->alpha && !m->alpha) return;
            if (m->alpha) page_set_alpha(&q, 1);

            uint16_t new_off = pocsag_pool_alloc(out_len);
            pocsag_pool_write(new_off, s_buf, out_len);
            q.offset = new_off;
            q.len = (uint16_t)out_len;
            page_set_long(&q, (out_len > PART_TEXT) ? 1u : 0u);
            pocsag_page_store_phys(pocsag_phys(j), &q);
            g_hdr_dirty = true;
            pocsag_hdr_flush();
            if (j == 0) g_cur_valid = false;
            return;
        }
    }

    storeNewPage(m, t, n, lost);
}

static void codeword(sl_t *m, uint32_t cw) {
    unsigned good = fix(&cw);

    if (g.mikeMode) {
        if (!good) {
            m->nBad++;
            m->dirty = DIRTY_WORDS;
        } else {
            if (good == 2u) m->nFixed++;
            if (m->dirty) {
                m->dirty--;
                if (good == 2u) good = 0;
            }
        }

        bool decodeAlpha   = (m->func == FUNC_NUMERIC) || (m->func == 3);
        bool decodeNumeric = (m->func == FUNC_NUMERIC);

        if (!good || cw + 1u < 2u) {
            if (!m->has) return;
            if (++m->badrun >= BAD_RUN) { closePage(m); return; }

            if (decodeAlpha) {
                unsigned left = m->ana + 20u;
                for (; left >= 7u; left -= 7u) adda(m, GAP);
                m->ana = (uint8_t)left;
                m->aacc = 0;
                m->ataint = left != 0u;
            }
            if (decodeNumeric) {
                unsigned left = m->na + 20u;
                for (; left >= 4u; left -= 4u) addn(m, GAP);
                m->na = (uint8_t)left;
                m->acc = 0;
                m->taint = left != 0u;
            }
            return;
        }

        m->ok++;
        m->live = 1;
        if (cw == IDLE) { closePage(m); return; }
        if (cw >> 31) {
            if (!m->has) return;
            m->badrun = 0;
            for (unsigned i = 30; i > 10u; i--) {
                unsigned bit = (cw >> i) & 1u;
                if (decodeAlpha) {
                    m->aacc |= (uint8_t)(bit << m->ana);
                    if (++m->ana == 7u) {
                        unsigned ch = m->aacc;
                        if (m->ataint) adda(m, GAP);
                        else if (ch < 128u) adda(m, ALPHA[ch]);
                        else if (m->actrl < 255u) m->actrl++;
                        m->ataint = 0;
                        m->aacc = m->ana = 0;
                    }
                }
                if (decodeNumeric) {
                    m->acc |= (uint8_t)(bit << m->na);
                    if (++m->na == 4u) {
                        unsigned ch = (uint8_t)NUMERIC[m->acc];
                        if (m->taint) addn(m, GAP);
                        else if (ch - 32u < 95u) addn(m, ch);
                        m->taint = 0;
                        m->acc = m->na = 0;
                    }
                }
            }
            return;
        }

        closePage(m);
        m->ric = (((cw >> 13) & 0x3FFFFu) << 3) | (m->word >> 1);
        m->func = (uint8_t)((cw >> 11) & 3u);
        m->at = g.n;
        m->has = 1;
        m->acc = m->na = m->len = m->taint = m->badrun = m->alpha = 0;
        m->alen = m->aacc = m->ana = m->ataint = m->actrl = 0;
        m->nlen = 0;
        pocsag_memset(m->text, 0, MSG_MAX);
        pocsag_memset(m->atext, 0, MSG_MAX);
        pocsag_memset(m->ntext, 0, MSG_MAX);
        m->nFixed = m->nBad = 0;
        return;
    }

    /* Mode standard */
    unsigned n = (m->func == FUNC_NUMERIC) ? 4u : 7u;
    if (!good || cw + 1u < 2u) {
        m->nBad++;
        if (!m->has) return;
        if (++m->badrun >= BAD_RUN) { closePage(m); return; }
        unsigned left = m->na + 20u;
        for (; left >= n; left -= n) addc(m, GAP);
        m->na = (uint8_t)left;
        m->acc = 0;
        m->taint = left != 0u;
        if (m->func == FUNC_NUMERIC) {
            left = m->ana + 20u;
            for (; left >= 7u; left -= 7u) adda(m, GAP);
            m->ana = (uint8_t)left;
            m->aacc = 0;
            m->ataint = left != 0u;
        }
        return;
    }
    if (good == 2u) m->nFixed++;
    m->ok++;
    m->live = 1;
    if (cw == IDLE) { closePage(m); return; }
    if (cw >> 31) {
        if (!m->has) return;
        m->badrun = 0;
        for (unsigned i = 30; i > 10u; i--) {
            unsigned bit = (cw >> i) & 1u;
            m->acc |= (uint8_t)(bit << m->na);
            if (++m->na == n) {
                unsigned ch = m->acc;
                if (n == 4u) ch = (uint8_t)NUMERIC[ch];
                if (m->taint) addc(m, GAP);
                else if (ch - 32u < 95u) addc(m, ch);
                m->taint = 0;
                m->acc = m->na = 0;
            }
            if (m->func == FUNC_NUMERIC) {
                m->aacc |= (uint8_t)(bit << m->ana);
                if (++m->ana == 7u) {
                    unsigned ch = m->aacc;
                    if (m->ataint) adda(m, GAP);
                    else if (ch - 32u < 95u) adda(m, ch);
                    else if (m->actrl < 255u) m->actrl++;
                    m->ataint = 0;
                    m->aacc = m->ana = 0;
                }
            }
        }
        return;
    }
    closePage(m);
    m->ric = (((cw >> 13) & 0x3FFFFu) << 3) | (m->word >> 1);
    m->func = (uint8_t)((cw >> 11) & 3u);
    m->at = g.n;
    m->has = 1;
    m->acc = m->na = m->len = m->taint = m->badrun = m->alpha = 0;
    m->alen = m->aacc = m->ana = m->ataint = m->actrl = 0;
    m->nFixed = m->nBad = 0;
}

__attribute__((noinline))
static void seqBit(sl_t *m, uint32_t b) {
    uint32_t sr = (m->sr << 1) | b;
    m->sr = sr;
    if (m->word == HUNT) {
        unsigned e = ones(sr ^ SYNC);
        if (e <= SYNC_ERR || e >= 32u - SYNC_ERR) {
            m->inv = e > 16u ? 0xFFFFFFFFu : 0u;
            m->word = 0;
            m->nb = 0;
            g.nSync++;
        }
        return;
    }
    if (++m->nb < 32u) return;
    m->nb = 0;
    uint32_t cw = sr ^ m->inv;
    if (m->word == BATCH_WORDS) {
        if (ones(cw ^ SYNC) <= SYNC_ERR || (m->excuse && m->live)) m->word = 0;
        else { closePage(m); m->word = HUNT; }
        m->excuse = m->live = 0;
        return;
    }
    codeword(m, cw);
    m->word++;
}

static void slice(sl_t *m, int32_t y) {
    int32_t a = y < 0 ? -y : y;
    if (a > m->amp) m->amp += (a - m->amp) >> 2;
    else m->amp -= m->amp >> 10;
    int32_t t = (m->amp * m->num) >> 3;
    int32_t r = m->rprev;
    if (y > t) r = 1;
    else if (y < -t) r = -1;
    m->phase += m->step;
    if ((r > 0) != (m->rprev > 0))
        m->phase += (32768 + (m->step >> 1) - m->phase) >> PLL_SHIFT;
    m->rprev = r;
    if (m->phase >= 65536) {
        m->phase -= 65536;
        seqBit(m, r <= 0);
    }
}

/* ============================================================
 * Affichage & LED
 * ============================================================ */
static void pocsag_audio_update(void) {
    const bool active = g.audioOn && g.rxLocked;
    if (g.audioActive == active) return;

    g.audioActive = active;
    if (active) GPIO_EnableAudioPath();
    else GPIO_DisableAudioPath();
}

static void ledTick(void) {
    const uint32_t now = pocsag_ticks_ms();

    if (g.rxLocked) {
        if (!g.rxLed) {
            g.led = 1;
            g.rxLed = true;
            BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, true);
            BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, true);
        }
        return;
    }
    if (g.rxLed) {
        g.rxLed = false;
        g.led = 0;
        g.ledNextMs = now;
        BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, false);
        BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, false);
    }
    if ((int32_t)(now - g.ledNextMs) < 0) return;

    if (g.led) {
        g.led = 0;
        BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, false);
        BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, false);
        const uint32_t period = g.hasUnread ? LED_PERIOD_UNREAD_MS : LED_PERIOD_SCAN_MS;
        const uint32_t on     = g.hasUnread ? LED_ON_UNREAD_MS     : LED_ON_SCAN_MS;
        g.ledNextMs = now + (period - on);
    } else {
        g.led = 1;
        if (g.hasUnread) BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, true);
        else BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, true);
        g.ledNextMs = now + (g.hasUnread ? LED_ON_UNREAD_MS : LED_ON_SCAN_MS);
    }
}

static void pocsag_channel_name_at(int8_t listIdx, uint16_t idx, char *dst, size_t maxLen) {
    if (maxLen) dst[0] = '\0';
    if (!g.mikeMode && idx >= g_chanCount) return;
    uint16_t n = 0;
    char buf[12];
    for (uint16_t ch = MR_CHANNEL_FIRST; ch <= MR_CHANNEL_LAST; ch++) {
        uint32_t freq = pocsag_channel_freq(ch);
        if (freq && pocsag_channel_in_list(ch, listIdx)) {
            if (n == idx) {
                SETTINGS_FetchChannelName(buf, ch);
                buf[10] = '\0';
                strncpy(dst, buf, maxLen - 1u);
                dst[maxLen - 1u] = '\0';
                return;
            }
            n++;
        }
    }
}

static void pocsag_channel_label_at(int8_t listIdx, uint16_t idx, char *dst, size_t maxLen) {
    if (!g.mikeMode && idx >= g_chanCount) { if (maxLen) dst[0] = '\0'; return; }
    if (g.showNames) {
        pocsag_channel_name_at(listIdx, idx, dst, maxLen);
    } else {
        uint32_t freq = g.mikeMode ? pocsag_channel_freq_at(listIdx, idx) : g_chanFreq[idx];
        sprintf(dst, "%u.%05u", (unsigned)(freq / 100000u), (unsigned)(freq % 100000u));
        RemoveTrailZeros(dst);
    }
}

static void pocsag_get_channel_label_for_freq(uint32_t freq, char *dst, size_t maxLen) {
    int8_t listIdx = pocsag_find_scanlist(POCSAG_LIST_NAME);
    if (listIdx >= 0) {
        for (uint16_t ch = MR_CHANNEL_FIRST; ch <= MR_CHANNEL_LAST; ch++) {
            uint32_t f = pocsag_channel_freq(ch);
            if (f && pocsag_channel_in_list(ch, listIdx) && f == freq) {
                char buf[12];
                SETTINGS_FetchChannelName(buf, ch);
                buf[10] = '\0';
                if (buf[0] != '\0') {
                    strncpy(dst, buf, maxLen - 1u);
                    dst[maxLen - 1u] = '\0';
                    return;
                }
                break;
            }
        }
    }
    if (!pocsag_freq_valid(freq)) {
        if (maxLen) dst[0] = '\0';
        return;
    }
    sprintf(dst, "%u.%05u", (unsigned)(freq / 100000u), (unsigned)(freq % 100000u));
}

__attribute__((noinline))
static void draw(void) {
    char s1[6]  __attribute__((aligned(4)));
    char s2[64] __attribute__((aligned(4)));
    unsigned lim = 0;

    UI_DisplayClear();
    UI_StatusClear();

    pocsag_cur_load();
    const page_t *p = &g_cur_page;

    /* ---- Barre de statut (en haut) ---- */
    if (g_hdr.count && !g.showScan) {
        if (g.mikeMode) {
            char freqStr[16];
            printFreq(freqStr, p->freq);
            UI_PrintStringSmallBold(freqStr, 0, 0, 0xFF);
        } else {
            char freqStr[24];
            char fBuf[16];
            if (pocsag_freq_valid(p->freq))
                printFreq(fBuf, p->freq);
            else
                strcpy(fBuf, "---.-----");
            snprintf(freqStr, sizeof(freqStr), "%s", fBuf);
            UI_PrintStringSmallBold(freqStr, 0, 0, 0xFF);
        }
    } else if (!g.showScan) {
        char r[20];
        sprintf(r, "R%u/%u", g.lastRssi, (unsigned)g.rssiFloor + POCSAG_RSSI_SKIP_MARGIN);
        GUI_DisplaySmallest(r, 60, 0, true, true);
    }

    if (g.mikeMode) {
        UI_PrintStringSmallBold("M", 96, 0, 0xFF);
    }
    if (g.audioOn) {
        UI_PrintStringSmallBold("S", 84, 0, 0xFF);
    }

    if (g.refresh == 0 || !g.battOk) {
        bool yielded = pocsag_afc_yield_adc();
        uint16_t v, cur;
        BOARD_ADC_GetBatteryInfo(&v, &cur);
        BOARD_ADC_GetBatteryInfo(&gBatteryVoltages[gBatteryCheckCounter++ % 4],
                                 &gBatteryCurrent);
        if (yielded) pocsag_afc_resume_adc();
        BATTERY_GetReadings(false);
        g.battOk = 1;
    }
    sprintf(s1, "%u%%", (unsigned)BATTERY_VoltsToPercent(gBatteryVoltageAverage));
    UI_PrintStringSmallBoldRight(s1, 127, 0xFF);

    /* ---- Corps : page courante ou mode scan ---- */
    if (!g.showScan && g_hdr.count) {
        char label[16];
        if (g.mikeMode) {
            pocsag_get_channel_label_for_freq(p->freq, label, sizeof(label));
        } else {
            const char *capName = pocsag_name_of(p->ric);
            if (g.cw) {
                snprintf(label, sizeof(label), "%lu", (unsigned long)p->ric);
            } else if (capName != NULL) {
                strncpy(label, capName, sizeof(label) - 1u);
                label[sizeof(label) - 1u] = '\0';
            } else {
                pocsag_get_channel_label_for_freq(p->freq, label, sizeof(label));
            }
        }
        UI_PrintStringSmallBold(label, 0, 0, 0);

        unsigned capsEnd = CAPS_END;
        char *o = s2 + sprintf(s2, "%u/%u", g.cur + 1u, g_hdr.count);
        capsEnd -= 4u * (unsigned)(o - s2);
        GUI_DisplaySmallestInverse(s2, (uint8_t)capsEnd, 0, false, true, CAPS_END);

        const unsigned w       = g.cw ? (ROW_CHARS + CW_COMPACT) : ROW_CHARS;
        const unsigned maxRows = g.cw ? 8u : ROWS;
        const unsigned y0      = g.cw ? 8u : 0u;
        unsigned rows = 0;

        for (unsigned i = 0; i < p->len; i += w, rows++) {
            unsigned n = p->len - i;
            unsigned r = rows - g.top;
            if (n > w) n = w;

            pocsag_pool_read((uint16_t)((p->offset + i) % POCSAG_POOL_SIZE), s2, n);

            for (unsigned j = 0; j < n; j++)
                if ((uint8_t)s2[j] == GAP) s2[j] = '?';

            if (!g.mikeMode && r == maxRows - 1u && (i + n < p->len)) {
                if (n + 1u < sizeof(s2)) {
                    if (n >= w && n > 0u) s2[n - 1u] = '>';
                    else s2[n++] = '>';
                }
            }
            s2[n] = '\0';
            if (r >= maxRows) continue;

            if (g.cw) {
                GUI_DisplaySmallest(s2, 0, (uint8_t)(y0 + r * 6u), false, true);
            } else {
                UI_PrintStringSmallBold(s2, 0, 0, (uint8_t)(1u + r));
            }
        }

        if (!g.cw && rows > ROWS)
            lim = rows - ROWS;
    } else if (g.showScan) {
        sprintf(s2, "SCAN %uCH %s", g.nCh, g.filterOn ? "F" : "R");
        UI_PrintStringSmallBold(s2, 0, 0, 0xFF);

        int8_t listIdx = pocsag_find_scanlist(POCSAG_LIST_NAME);
        if (listIdx >= 0) {
            static const uint8_t colX[2] = { 0u, 127u };
            const uint16_t maxCells = 14u;
            uint16_t startIdx = 0;

            if (g.nCh > maxCells) {
                uint16_t curPos = 0;
                for (uint16_t k = 0; k < g.nCh; k++) {
                    uint32_t fk = g.mikeMode ? pocsag_channel_freq_at(listIdx, k) : g_chanFreq[k];
                    if (fk == g.current_freq) {
                        curPos = k;
                        break;
                    }
                }
                if (curPos >= maxCells / 2u) {
                    startIdx = (uint16_t)(curPos - maxCells / 2u);
                    if (startIdx + maxCells > g.nCh)
                        startIdx = (uint16_t)(g.nCh - maxCells);
                }
            }

            char label[12];
            uint16_t idx = startIdx;
            for (uint16_t cell = 0; cell < maxCells && idx < g.nCh; idx++) {
                uint32_t fr = pocsag_channel_freq_at(listIdx, idx);
                if (!fr) continue;
                pocsag_channel_label_at(listIdx, idx, label, sizeof(label));
                if (!g.mikeMode && idx < 32u && (g.msgChMask & (1u << idx))) {
                    size_t len = strlen(label);
                    if (len + 1u < sizeof(label)) {
                        label[len] = '>';
                        label[len + 1u] = '\0';
                    }
                }
                uint8_t col = (uint8_t)(cell / 7u);
                uint8_t row = (uint8_t)(cell % 7u);
                uint8_t y   = row;
                if (col == 0) {
                    UI_PrintStringSmallBold(label, colX[0], 0, y);
                } else {
                    UI_PrintStringSmallBoldRight(label, colX[1], y);
                }
                cell++;
            }
        }
    } else {
        g.showScan = true;
        g.redraw |= REDRAW_ON;
    }

    g.lim = (uint8_t)lim;
}

/* ============================================================
 * Clavier & house-keeping
 * ============================================================ */
static void handleKeys(void) {
    if (g.rxLocked) return;

    const uint32_t now = pocsag_ticks_ms();
    uint8_t key = KEYBOARD_GetKey();
    const uint8_t debounceMax = g.mikeMode ? 100u : KEY_DEBOUNCE_MAX_MS;

    if (key == KEY_INVALID) {
        if (g.keyDown) {
            if (!g.invalidAt) {
                g.invalidAt = now ? now : 1u;
            } else if ((uint32_t)(now - g.invalidAt) >= debounceMax) {
                g.keyDown   = false;
                g.repKey    = 0;
                g.invalidAt = 0;
                g.prevKey   = KEY_INVALID;
            }
        } else {
            g.prevKey = KEY_INVALID;
        }
        return;
    }
    g.invalidAt = 0;

    const bool newPress = !g.keyDown || (key != g.prevKey);
    if (newPress) {
        g.prevKey = key;
        g.repKey  = key;
        g.keyDown = true;
        g.repNext = now + KEY_REPEAT_DELAY_MS;
    }

    bool fire = newPress;
    if (!fire && key == g.repKey && (key == KEY_UP || key == KEY_DOWN)) {
        if ((int32_t)(now - g.repNext) >= 0) {
            g.repNext = now + KEY_REPEAT_PERIOD_MS;
            fire = true;
        }
    }
    if (!fire) return;

    BACKLIGHT_TurnOn();
    g.redraw |= REDRAW_ON;

    int d = (key == KEY_DOWN) - (key == KEY_UP);

    if (key == KEY_EXIT) {
        if (!g.showScan) {
            g.showScan = true;
            g.redraw |= REDRAW_ON;
            g.hasUnread = false;
        } else {
            g.running = false;
            g_pocsagScanStop = true;
        }
        return;
    }

    if (d) {
        if (g.showScan) {
            if (g_hdr.count) {
                g.showScan = false;
                g.hasUnread = false;
                g.redraw |= REDRAW_ON;
            }
        } else {
            if (!g_hdr.count) return;
            g.hasUnread = false;
            int stepTop = g.mikeMode ? d : (d * 4);
            int nextTop = (int)g.top + stepTop;
            if (nextTop < 0) nextTop = 0;
            if (nextTop > (int)g.lim) nextTop = (int)g.lim;
            if (nextTop != (int)g.top) {
                g.top = (uint8_t)nextTop;
            } else {
                int count = (int)g_hdr.count;
                int nc = ((int)g.cur + d) % count;
                if (nc < 0) nc += count;
                g.cur = (uint16_t)nc;
                g.top = 0;
                g_cur_valid = false;
            }
        }
        return;
    }

    if (key == KEY_2) {
        g.cur = 0; g.nOk = 0; g.top = 0;
        g.nSync = 0; g.nHits = 0; g.nWords = 0;
        g.msgChMask = 0;
        for (unsigned k = 0; k < NSL_DUAL; k++) g_sl[k].ok = 0;
        g.hasUnread = false;
        pocsag_flash_wipe();
        g.showScan = true;
        g.redraw |= REDRAW_ON;
        return;
    }

    if (key == KEY_STAR) {
        if (g.showScan) {
            g.showNames ^= 1u;
        } else {
            g.cw ^= 1u;
            g.top = 0;
            g_cur_valid = false;
        }
        g.redraw |= REDRAW_ON;
        return;
    }

    if (key == KEY_1) {
        g.audioOn ^= 1u;
        BK4819_SetAF(g.audioOn ? BK4819_AF_FM : BK4819_AF_MUTE);
        pocsag_audio_update();
        g.redraw |= REDRAW_ON;
        return;
    }

    if (key == KEY_4) {
        g.filterOn ^= 1u;
        g.redraw |= REDRAW_ON;
        return;
    }

    if (key == KEY_6) {
        g.mikeMode = !g.mikeMode;
        g.redraw |= REDRAW_ON;
        return;
    }
}

static void backlightTick(void) {
    BACKLIGHT_Update();
    if (gNextTimeslice_500ms) {
        gNextTimeslice_500ms = false;
        if (gBacklightCountdown_500ms > 0) --gBacklightCountdown_500ms;
        if (gEeprom.BACKLIGHT_TIME < 61 && gBacklightCountdown_500ms == 0) BACKLIGHT_TurnOff();
    }
}

static void houseSlow(void) {
    ledTick();
    backlightTick();
}

static void houseLight(void) {
    ledTick();
    backlightTick();
}

static void house(void) {
    ledTick();
    if (g.inListen) return;
    handleKeys();
    if (g_pocsagScanStop) return;
    if (g.redraw & REDRAW_FRAME) BACKLIGHT_TurnOn();
    backlightTick();
    if (++g.refresh >= REFRESH_SLOTS) g.redraw |= REDRAW_ON;
    if (!g.redraw) return;
    g.redraw = 0;
    g.refresh = 0;
    draw();
    ST7565_BlitStatusLine();
    ST7565_BlitFullScreen();
}

static void pocsag_settle(void) {
    if (g.mikeMode) {
        SYSTEM_DelayMs(POCSAG_SETTLE_MS);
        return;
    }
    const uint32_t t0 = pocsag_ticks_ms();
    while ((uint32_t)(pocsag_ticks_ms() - t0) < POCSAG_SETTLE_MS) {
        handleKeys();
        if (g_pocsagScanStop) return;
    }
}

/* ============================================================
 * Écoute d'un canal & accord rapide
 * ============================================================ */
static uint16_t listen(uint32_t dwell_ms, uint16_t *out_baud) {
    sl_t *sl = g_sl;
    int32_t box4[4] = {0, 0, 0, 0}, sum4 = 0, dc = (int32_t)(BIAS_CODE << 4);
    unsigned bi = 0;

    const unsigned nSlicers = g.mikeMode ? NSL : NSL_DUAL;
    const uint16_t baudA = g.baud;
    const uint16_t baudB = (g.baud == BAUD_512) ? BAUD_1200 : BAUD_512;

    for (unsigned k = 0; k < nSlicers; k++) {
        uint16_t b = g.mikeMode ? baudA : ((k < NSL) ? baudA : baudB);
        pocsag_reset_slicer_common(&sl[k], (uint8_t)k, (uint8_t)(2u + (k % NSL)), b);
    }
    g.sl = sl;

    uint16_t good = 0, bad = 0, q = 0;
    uint8_t run = 0;

    const uint32_t start = g.n;
    const uint16_t sync0 = g.nSync;
    uint32_t lastBatch = 0;
    bool active = false;
    uint32_t next = pocsag_cycles_48mhz();
    uint16_t cnt = 0;
    uint16_t lockedBaud = 0;

    g.busyFor = 0;
    g.rxLocked = false;
    g.inListen = true;
    pocsag_audio_update();

    while (!g_pocsagScanStop) {
        while ((int32_t)(pocsag_cycles_48mhz() - next) < 0) {
            if (g_pocsagScanStop) break;
        }
        if (g_pocsagScanStop) break;
        next += CYC_PER_SAMPLE;
        g.n++;

        int32_t adc = pocsag_af_capture_sample();
        dc += ((adc << 4) - dc) >> 7;
        int32_t x = adc - (dc >> 4);
        sum4 += x - box4[bi & 3u];
        box4[bi & 3u] = x;
        bi = (bi + 1u) & 3u;

        unsigned refIdx = 0;
        uint16_t refBaud = BAUD_1200;
        if (!g.mikeMode) {
            refBaud = lockedBaud ? lockedBaud : BAUD_1200;
            refIdx = (refBaud == BAUD_512)
                ? ((baudA == BAUD_512) ? 0u : NSL)
                : ((baudA == BAUD_1200) ? 0u : NSL);
        }

        int32_t before = sl[refIdx].rprev;
        for (unsigned k = 0; k < nSlicers; k++) slice(&sl[k], sum4);

        if (run < 255u) run++;
        if (sl[refIdx].rprev != before) {
            if (g.mikeMode || refBaud == BAUD_1200) {
                const unsigned m = run & 7u;
                const unsigned err = (m <= 4u) ? m : (8u - m);
                if (run >= 6u && run <= 44u && err <= 1u) good++;
                else bad++;
                if (run >= 3u && run <= 44u && (m == 3u || m == 4u || m == 5u)) q++;
            } else {
                const unsigned spb = 19u;
                const unsigned rem = run % spb;
                const unsigned err = (rem <= spb / 2u) ? rem : (spb - rem);
                if (run >= 14u && run <= 95u && err <= 2u) good++;
                else bad++;
                if (run >= 9u && run <= 95u && err <= 5u) q++;
            }
            run = 0;
        }

        if (g.mikeMode) {
            if (cnt < HOUSE_EVERY) {
                cnt++;
            } else {
                cnt = 0;
                if (!active) houseLight();
                else ledTick();
                if (g_pocsagScanStop) break;
                house();
                while ((int32_t)(pocsag_cycles_48mhz() - next) >= 0) {
                    next += CYC_PER_SAMPLE;
                    g.n++;
                    for (unsigned k = 0; k < NSL; k++) {
                        if (sl[k].word == BATCH_WORDS) sl[k].excuse = 1;
                        sl[k].phase += sl[k].step;
                        if (sl[k].phase >= 65536) {
                            sl[k].phase -= 65536;
                            seqBit(&sl[k], 0);
                        }
                    }
                }
            }
        } else {
            if (++cnt >= HOUSE_EVERY) {
                cnt = 0;
                houseSlow();
            }
            if (!lockedBaud) {
                bool syncA = false, syncB = false;
                for (unsigned k = 0; k < NSL; k++)
                    if (sl[k].word != HUNT) syncA = true;
                for (unsigned k = NSL; k < NSL_DUAL; k++)
                    if (sl[k].word != HUNT) syncB = true;
                if (syncA) lockedBaud = baudA;
                else if (syncB) lockedBaud = baudB;
            }
        }

        bool inBatch = false;
        for (unsigned k = 0; k < nSlicers; k++)
            if (sl[k].word != HUNT) inBatch = true;
        if (inBatch) lastBatch = g.n;

        const uint32_t elapsed = g.n - start;
        if (!active) {
            if (g.nSync != sync0 ||
                (good >= POCSAG_LOCK_GOOD && bad * POCSAG_LOCK_RATIO <= good)) {
                active = true;
                g.rxLocked = true;
                pocsag_audio_update();
                g.nHits++;
                lastBatch = g.n;
            } else if (elapsed >= MS_SAMPLES(dwell_ms)) {
                g.lastGood = good; g.lastBad = bad; g.lastQ = q;
                if (out_baud) *out_baud = 0;
                g.rxLocked = false;
                pocsag_audio_update();
                g.inListen = false;
                return 0;
            }
            continue;
        }
        if (g.nSync == sync0) {
            if (elapsed >= MS_SAMPLES(POCSAG_SYNC_WAIT_MS)) break;
        } else if (!inBatch && g.n - lastBatch >= MS_SAMPLES(POCSAG_END_MS)) {
            break;
        }
        if (elapsed >= MS_SAMPLES(POCSAG_MAX_RX_MS)) break;
    }

    g.rxLocked = false;
    pocsag_audio_update();
    for (unsigned k = 0; k < nSlicers; k++) {
        closePage(&sl[k]);
        g.nWords += sl[k].ok;
    }
    g.inListen = false;
    if (out_baud) *out_baud = lockedBaud;
    return lockedBaud;
}

static uint16_t g_rx30;

static void pocsag_tune(uint32_t f) {
    BK4819_SetFrequency(f);
    BK4819_PickRXFilterPathBasedOnFrequency(f);
    BK4819_WriteRegister(BK4819_REG_30, 0x200);
    BK4819_WriteRegister(BK4819_REG_30, g_rx30);
}

/* ============================================================
 * APP_RunPocsagScan
 * ============================================================ */
void APP_RunPocsagScan(void) {
    int8_t listIdx = pocsag_find_scanlist(POCSAG_LIST_NAME);
    if (listIdx < 0) {
        UI_DisplayClear();
        UI_PrintStringSmallBold("NO " POCSAG_LIST_NAME " LIST", 0, 0, 2);
        ST7565_BlitFullScreen();
        SYSTEM_DelayMs(1500);
        g_pocsagScanStop = true;
        return;
    }

    pocsag_hdr_load();
    pocsag_names_load();

    bool truncated = false;
    g.nCh = pocsag_load_channels(listIdx, &truncated);
    if (truncated) {
        UI_DisplayClear();
        UI_PrintStringSmallBold("MAX 30 LOADED", 0, 0, 2);
        ST7565_BlitFullScreen();
        SYSTEM_DelayMs(1500);
    }

    if (!g.nCh) {
        UI_DisplayClear();
        UI_PrintStringSmallBold("NO CH IN LIST", 0, 0, 2);
        ST7565_BlitFullScreen();
        SYSTEM_DelayMs(1500);
        g_pocsagScanStop = true;
        return;
    }

    const uint16_t r2b = BK4819_ReadRegister((BK4819_REGISTER_t)REG_2B);
    const uint16_t r73 = BK4819_ReadRegister((BK4819_REGISTER_t)REG_73);
    const uint16_t r48 = BK4819_ReadRegister((BK4819_REGISTER_t)REG_48);

    GPIO_DisableAudioPath();
    pocsag_af_capture_open();

    uint32_t first_freq = pocsag_channel_freq_at(listIdx, 0);
    BK4819_ToggleGpioOut(BK4819_GPIO0_PIN28_RX_ENABLE, true);
    BK4819_SetFrequency(first_freq);
    BK4819_PickRXFilterPathBasedOnFrequency(first_freq);
    BK4819_SetFilterBandwidth(BK4819_FILTER_BW_WIDE, false);
    BK4819_RX_TurnOn();
    g_rx30 = BK4819_ReadRegister(BK4819_REG_30);
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_2B, (uint16_t)((r2b | 0x0700u) & ~0x0007u));
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_73, (uint16_t)(r73 | 0x0010u));
    BK4819_SetAF(BK4819_AF_MUTE);
    BACKLIGHT_TurnOn();
    g_cyc_base = APP_CYC_DIAGNOSTIC_START - pocsag_cycles_raw();
    g.redraw = REDRAW_ON;

    g.baud = BAUD_1200;
    g.rssiFloor = 0;
    g.rssiCalCount = 0;
    g.rssiFloorSet = false;
    g.lastRssi = 0;
    g.repKey = 0;
    g.repNext = 0;
    g.invalidAt = 0;
    g.keyDown = false;
    g.hasUnread = false;
    g.audioOn = false;
    g.audioActive = false;
    g.filterOn = true;
    g.led = 0;
    g.rxLocked = false;
    g.rxLed = false;
    g.inListen = false;
    g.ledNextMs = pocsag_ticks_ms() + LED_ON_SCAN_MS;
    g.showScan = true;
    pocsag_memset(g_seen, 0, sizeof(g_seen));

    uint32_t tuned = first_freq;
    pocsag_settle();

    for (uint16_t i = 0; !g_pocsagScanStop; i = (uint16_t)((i + 1u) % g.nCh)) {
        g.nCh = pocsag_load_channels(listIdx, NULL);
        if (!g.nCh) { i = 0; SYSTEM_DelayMs(50); continue; }
        if (i >= g.nCh) i = 0;

        uint32_t freq = pocsag_channel_freq_at(listIdx, i);
        if (!freq) continue;

        if (g.mikeMode) {
            uint8_t mod = pocsag_channel_mod_at(listIdx, i);
            g.baud = (mod == MODULATION_AM) ? BAUD_512 : BAUD_1200;
        }

        g.current_freq = freq;
        if (g.current_freq != tuned) {
            tuned = g.current_freq;
            pocsag_tune(tuned);
            pocsag_settle();
        }

        const uint16_t rssi = pocsag_read_rssi();
        g.lastRssi = rssi;

        if (g.rssiCalCount < POCSAG_RSSI_CAL_CHANNELS) {
            if (g.rssiCalCount == 0 || rssi < g.rssiFloor)
                g.rssiFloor = (uint8_t)rssi;
            g.rssiCalCount++;
            g.rssiFloorSet = true;
        }

        if (g.rssiFloorSet &&
            rssi <= (uint16_t)g.rssiFloor + POCSAG_RSSI_SKIP_MARGIN) {
            g.redraw |= REDRAW_ON;
            house();
            continue;
        }

        uint32_t dwell = POCSAG_DWELL_MIN_MS;
        if (rssi > (uint16_t)g.rssiFloor + 2u * POCSAG_RSSI_SKIP_MARGIN)
            dwell = POCSAG_DWELL_MAX_MS;

        const uint16_t before = g.nOk;
        uint16_t detected = 0;
        listen(dwell, &detected);
        if (!g.mikeMode && detected) g.baud = detected;
        if (g.nOk != before) {
            g.cur = 0; g.top = 0;
            g_cur_valid = false;
            g.led = 0;
            g.showScan = false;
            g.redraw |= REDRAW_FRAME;
        }
        house();
    }

    GPIO_DisableAudioPath();
    g.audioActive = false;
    BK4819_SetAF(BK4819_AF_MUTE);
    pocsag_af_capture_close();
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_2B, r2b);
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_73, r73);
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_48, r48);
    BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, false);
    BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, false);
    pocsag_names_flush();
    BACKLIGHT_TurnOn();
}

#endif /* ENABLE_POCSAG */