/* pocsag.c — scan POCSAG résident (scanlist « POCSAG »), décodage 1200/512 bauds
 *
 * Le décodeur (filtre, 3 slicers à hystérésis, DPLL, mot de synchro dans
 * les deux polarités, BCH avec correction d'un bit, assemblage des pages) est
 * celui de l'app POCSAG RX, inchangé, étendu au 512 bauds.
 *
 * BAUD
 *  - Le baudrate est FIXÉ par la modulation du canal dans la scanlist :
 *    AM → 512 bauds, FM → 1200 bauds. Le récepteur reste toujours en NFM.
 *    Détection automatique dans listen() : les deux bauds sont testés en
 *    parallèle (NSL_DUAL), verrouillage sur le premier sync trouvé.
 *
 * SCAN RAPIDE PAR SEUIL RSSI
 *  - Les canaux de la scanlist « POCSAG » sont mis en cache en RAM
 *    (g_chanFreq) au démarrage ; plus de relecture flash à chaque tour.
 *  - Sur chaque canal : accord, POCSAG_SETTLE_MS (12 ms) de stabilisation,
 *    puis LECTURE DU RSSI. Si RSSI <= plancher + marge, on saute
 *    immédiatement au canal suivant (aucun dwell). Sinon, on lance le
 *    dwell (40 ms si signal marginal, 100 ms si signal franc).
 *  - Le plancher de bruit est calibré sur les 16 premiers canaux du
 *    premier tour, puis figé. La marge est POCSAG_RSSI_SKIP_MARGIN (6).
 *  - Rien : canal suivant. Trouvé : on décode jusqu'à la fin de l'émission
 *    (plus aucun lot pendant POCSAG_END_MS), puis on affiche la ou les pages
 *    reçues avec la fréquence en en-tête, et le scan reprend.
 *
 * LED
 *  - Clignote toutes les 5 s en scan normal, toutes les 1 s si au moins
 *    un message reçu n'a pas été lu (hasUnread). Le clignotement est
 *    cadencé par pocsag_ticks_ms() et fonctionne aussi pendant listen()
 *    via houseLight().
 *
 * AUDIO (touche 1)
 *  - La touche 1 bascule l'écoute du son RX (plus de hold) : toggle
 *    audioOn, active/désactive le chemin audio et l'AF du BK4819.
 *
 * FILTRAGE DES MESSAGES (touche 4, actif par défaut)
 *  - Quand le filtre est actif :
 *      · rejet des messages de moins de POCSAG_MIN_MSG_LEN (10) caractères
 *        (les tone-only ont len == 0 et sont donc aussi ignorés) ;
 *      · rejet des messages numériques purs (func=0 sans alpha) ;
 *      · rejet des messages dont plus de la moitié des caractères sont des
 *        GAP (2*gaps > n) ;
 *      · rejet des pages dont trop de mots BCH ont été corrigés
 *        (nBad + nFixed > 16 et nFixed*2 > nBad+nFixed) ;
 *      · rejet des messages sans AUCUN alphanumérique (lettre OU chiffre) :
 *        le bruit (|%, -- .) est jeté, mais les numéros de téléphone
 *        (555-1234) et les pages numériques (---- 911 ----) sont gardés.
 *  - Quand le filtre est désactivé (indicateur "RAW" en scan) :
 *      · TOUT passe, y compris les numériques purs, les messages courts,
 *        les pages bruitées et les pages sans alphanumérique.
 *  - Numérique (Option B) : preferAlpha() est conservée pour rattraper
 *    les messages alpha émis par erreur sur func=0.
 *  - BCH : les mots corrigés (1 bit) sont comptés (nFixed) ainsi que les
 *    mots non corrigeables (nBad).
 *
 * ANTI-DOUBLON (DEC-4.3)
 *  - Anneau RAM de 16 empreintes FNV-1a (capcode + fonction + texte).
 *    Une page identique à une page vue il y a <= 600 s est ignorée
 *    (pas d'écriture flash, pas de toast, pas de compteur). Évite
 *    l'usure flash sur les pagers qui répètent, et le bruit en liste.
 *
 * FILTRE CAPCODE / NOMS (DEC-24)
 *  - g_capFilter : si != 0, seules les pages de ce capcode sont gardées
 *    (0 = tout garder). Un capcode filtré garde ses tone-only (alerte
 *    du pager, "(tone only)" affiché).
 *  - g_names[NOMS] : jusqu'à 16 noms de capcodes (12 caractères ASCII
 *    imprimables), chargés depuis le secteur POCSAG_NAMES_FLASH_ADDR.
 *    Un capcode nommé voit son nom affiché à la place du RIC.
 *  - Un capcode nommé garde ses tone-only (DEC-24.1).
 *
 * PARTIES DE PAGE LONGUE (DEC-4.5)
 *  - Une page de plus de PART_TEXT (64) caractères porte le flag
 *    PAGE_FLAG_LONG (bit 4 de flags). L'UI peut afficher un indicateur
 *    de partie. La fusion inter-pages de closePage() reste en place
 *    (plus économe en flash qu'un découpage).
 *
 * STOCKAGE (flash externe, 0x012000–0x017FFF, 24 576 o, 6 secteurs de 4 Ko)
 *   [0x012000, 0x012010) : en-tête (16 o)
 *                          magic + crc + pool_head + count + head + _pad
 *   [0x012010, 0x012C90) : anneau pages (200 × 16 o = 3 200 o)
 *   [0x012C90, 0x017000) : pool froid (~17 776 o, circulaire)
 *   [0x017000, 0x018000) : noms de capcodes (16 × 16 o = 256 o + marge)
 *
 * AFFICHAGE
 *  - Écran avant messages : touche '*' alterne noms des canaux / fréquences.
 *  - Messages reçus : nom du capcode (si connu) ou nom du canal (ou
 *    fréquence) affiché en en-tête, fréquence en négatif dans la barre.
 *  - En affichage message, EXIT revient à l'écran SCAN (messages conservés).
 *  - En affichage SCAN, UP/DOWN ouvre l'affichage des messages.
 *  - En affichage SCAN, EXIT quitte POCSAG.
 *
 * Touches : EXIT quitte/revient · UP/DOWN pages ou ouvre les messages ·
 *            * alterne noms/fréquences en scan · 2 efface les pages ·
 *            1 bascule l'audio RX · 4 active/désactive le filtrage.
 *  - La scanlist « POCSAG » est plafonnée à POCSAG_MAX_CHANNELS (30).
 *
 * RÉACTIVITÉ CLAVIER (patch)
 *  - handleKeys() est appelé tous les KEY_SCAN_EVERY (32) échantillons
 *    (~3.3 ms à 9600 Hz) directement dans la boucle de listen(), y compris
 *    dans l'attente active du prochain échantillon.
 *  - ledTick()/backlightTick() restent à HOUSE_EVERY (192) ~20 ms.
 *  - Un draw() est déclenché dès qu'une touche a marqué g.redraw, même en
 *    plein listen(), pour un retour visuel immédiat.
 *  - SYSTEM_DelayMs(POCSAG_SETTLE_MS) est remplacé par pocsag_settle(),
 *    qui scrute le clavier pendant l'attente.
 *  - KEY_DEBOUNCE_MAX_MS réduit de 100 à 40 ms (relâchement plus rapide).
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

/* ============================================================
 * Constantes POCSAG (app POCSAG RX)
 * ============================================================ */
#define BIAS_CODE      2048u
#define FS             9600u
#define CYC_PER_SAMPLE (48000000u / FS)

/* Scrutation clavier rapide (~3.3 ms à 9600 Hz) */
#define KEY_SCAN_EVERY 32u
/* Scrutation LED/backlight (~20 ms) */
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
#define DIRTY_WORDS 1u      /* Ne bloque plus les 8 mots suivants après une erreur BCH */

#define BAUD_1200   1200u
#define BAUD_512    512u

#define SYNC        0x7CD215D8u
#define IDLE        0x7A89C197u
#define GEN         0x769u
#define SYNC_ERR    3u      /* Tolère jusqu'à 3 bits faux sur le mot de synchro (32 bits) */
#define BATCH_WORDS 16u
#define HUNT        0xFFu
#define FUNC_NUMERIC 0u
#define AUTO_MIN_ALPHA 6u
#define AUTO_MIN_LETTERS 4u
#define AUTO_MARGIN    9
#define MSG_MAX     254u       /* plafond stockage/affichage (fusion incluse) */
#define GAP         0x7Fu
#define BAD_RUN     10u      /* Tolère 5 mots consécutifs mauvais avant de couper la page */

/* Seuil de rejet des messages trop courts (tone-only inclus). */
#define POCSAG_MIN_MSG_LEN  10u

/* MODIF DEC-4.2 : seuil alphanumérique (lettre OU chiffre) */
/* (plus de POCSAG_MIN_LETTERS : on teste l'alphanumérique global) */

/* MODIF DEC-4.3 : anti-doublon */
#define SEEN_SLOTS   16u
#define REPEAT_S     600u

/* MODIF DEC-24 : noms de capcodes */
#define POCSAG_NAMES   16u
#define POCSAG_NAME_MAX 12u

/* MODIF DEC-4.5 : page longue */
#define PART_TEXT    64u
#define PAGE_FLAG_LONG  4u   /* bit 4 de page_t.flags */

/* ============================================================
 * Stockage flash (0x012000–0x017FFF, 24 576 o, 6 secteurs de 4 Ko)
 * ============================================================ */
#define POCSAG_FLASH_BASE        0x012000u
#define POCSAG_FLASH_END         0x018000u

#define MAX_MSGS                 200u

#define POCSAG_META_FLASH_ADDR   (POCSAG_FLASH_BASE)                       /* 0x012000 */
#define POCSAG_META_SIZE         16u
#define POCSAG_PAGES_FLASH_ADDR  (POCSAG_META_FLASH_ADDR + POCSAG_META_SIZE)  /* 0x012010 */

/* MODIF : secteur dédié aux noms de capcodes, après le pool froid */
#define POCSAG_NAMES_FLASH_ADDR  (POCSAG_FLASH_END - 0x1000u)  /* 0x017000 */
#define POCSAG_NAMES_MAGIC       0x4E414D45u  /* "NAME" */

/* Layout texte */
#define NOTEXT_X        28
#define TITLE_X         2u
#define CAPS_END        127u
#define ROW_CHARS       18u
#define CW_COMPACT      14u
#define ROWS            6u

/* Répétition touches UP/DOWN, en millisecondes réelles. */
#define KEY_REPEAT_DELAY_MS   320u
#define KEY_REPEAT_PERIOD_MS   85u
#define KEY_DEBOUNCE_MAX_MS    40u  /* tolérance KEY_INVALID (rebond) — réduit de 100 à 40 ms */

/* LED */
#define LED_ON_SCAN_MS        200u   /* 200 ms allumée en scan */
#define LED_PERIOD_SCAN_MS    1000u  /* toutes les 1 s */
#define LED_ON_UNREAD_MS       100u  /* flash court si non lu */
#define LED_PERIOD_UNREAD_MS   300u  /* toutes les 300 ms */

/* ============================================================
 * Paramètres du scan
 * ============================================================ */
#define POCSAG_LIST_NAME    "POCSAG"
#define POCSAG_MAX_CHANNELS 30u

#define POCSAG_SETTLE_MS       12u   /* 12 ms pour verrouillage PLL et stabilisation DC audio */

#define POCSAG_DWELL_MIN_MS     40u
#define POCSAG_DWELL_MAX_MS    100u

#define POCSAG_RSSI_SKIP_MARGIN   6u
#define POCSAG_RSSI_CAL_CHANNELS 16u

#define POCSAG_LOCK_GOOD    24u
#define POCSAG_LOCK_RATIO   4u
#define POCSAG_SYNC_WAIT_MS 1500u
#define POCSAG_END_MS       300u
#define POCSAG_MAX_RX_MS    6000u

#define MS_SAMPLES(ms)  ((uint32_t)(ms) * (FS / 1000u))

/* ============================================================
 * Structures
 * ============================================================ */

typedef struct {
    uint32_t ric;      /* identifiant destinataire                */
    uint32_t freq;     /* fréquence en Hz                         */
    uint16_t offset;   /* offset du texte dans le pool froid      */
    uint16_t len;      /* longueur du texte (0..MSG_MAX)          */
    uint8_t  flags;    /* bits 1:0 func | 2 alpha | 3 baud | 4 long */
    uint8_t  _pad[3];  /* réservé / alignement                    */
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
    uint16_t len;      /* uint16_t : MSG_MAX > 255 */
    uint8_t  num;
    uint8_t  dirty;
    uint8_t  nb;
    uint8_t  word;
    uint8_t  has;
    uint8_t  func;
    uint8_t  alpha;
    uint16_t alen;     /* uint16_t : MSG_MAX > 255 */
    uint8_t  aacc, ana, ataint, actrl;
    uint8_t  acc, na;
    uint8_t  taint;
    uint8_t  badrun;
    uint8_t  excuse;
    uint16_t ok;
    uint16_t nFixed;   /* mots corrigés (1 bit) */
    uint16_t nBad;     /* mots non corrigeables */
    uint16_t step;
    uint16_t dup;
    uint8_t  live;
    char     text[MSG_MAX];
    char     atext[MSG_MAX];
} sl_t;

typedef struct {
    uint32_t magic;      /* 4  */
    uint32_t crc;        /* 4  */
    uint16_t pool_head;  /* 2  */
    uint16_t count;      /* 2  */
    uint16_t head;       /* 2  */
    uint16_t _pad;       /* 2  = 16 */
} pocsag_hdr_t;

_Static_assert(sizeof(pocsag_hdr_t) == 16u, "hdr doit faire 16 octets");

#define POCSAG_META_MAGIC  0x504F4353u     /* "POCS" */

_Static_assert(sizeof(page_t) == 16u, "page_t doit faire 16 octets");

#define POCSAG_POOL_FLASH_ADDR  (POCSAG_PAGES_FLASH_ADDR + MAX_MSGS * (uint32_t)sizeof(page_t))
#define POCSAG_POOL_SIZE        (POCSAG_NAMES_FLASH_ADDR - POCSAG_POOL_FLASH_ADDR)

_Static_assert(POCSAG_POOL_FLASH_ADDR < POCSAG_NAMES_FLASH_ADDR,
               "le pool froid doit être non vide");
_Static_assert(POCSAG_POOL_SIZE < 65536u,
               "offset pool en uint16_t : pool < 64 Ko");

/* MODIF DEC-24 : entrée de nom de capcode (16 o) */
typedef struct {
    uint32_t capcode;   /* 0 = entrée libre ; 1..2097151 = valide */
    char     name[POCSAG_NAME_MAX];
} pocsag_name_t;

_Static_assert(sizeof(pocsag_name_t) == 16u, "pocsag_name_t doit faire 16 octets");

/* MODIF DEC-4.3 : empreinte anti-doublon */
typedef struct {
    uint32_t hash;   /* 0 = entrée libre */
    uint32_t at;     /* tick en secondes (gGlobalSysTickCounter*10/1000) */
} seen_t;

/* ============================================================
 * État global (RAM minimale)
 * ============================================================ */
static sl_t          g_sl[NSL_DUAL];

static pocsag_hdr_t  g_hdr;
static bool          g_hdr_dirty;

static page_t        g_cur_page;
static bool          g_cur_valid;

static char          g_pool_ram[MSG_MAX];
static char          s_merged[MSG_MAX];
static char          s_old[MSG_MAX];

/* MODIF DEC-4.3 : anneau anti-doublon */
static seen_t        g_seen[SEEN_SLOTS];

/* MODIF DEC-24 : table des noms de capcodes */
static pocsag_name_t g_names[POCSAG_NAMES];
static bool          g_names_dirty;
static uint32_t      g_capFilter;   /* 0 = tout, sinon capcode filtré */

/* MODIF : cache RAM des canaux de la scanlist POCSAG */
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
    uint8_t  cw;          /* 0 = grande police, 1 = petite police */
    uint8_t  showNames;   /* 0 = fréquences, 1 = noms des canaux en scan */
    uint8_t  refresh;
    uint8_t  top, lim;
    uint16_t nOk;
    uint8_t  led;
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
    bool     hasUnread;      /* au moins un message non lu */
    uint32_t ledNextMs;      /* prochain toggle LED */
    bool     audioOn;        /* touche 1 : audio HP activé */
    bool     showScan;       /* true = écran SCAN, false = écran messages */
    bool     filterOn;       /* touche 4 : filtrage des messages actif */
    sl_t     *sl;
    uint32_t msgChMask;   /* bit i = canal i ayant reçu un message */
} g = { .cw = 0, .showNames = 1, .baud = BAUD_1200, .showScan = true, .filterOn = true };

volatile bool g_pocsagScanStop = false;

/* ============================================================
 * Helpers
 * ============================================================ */
static void *pocsag_memset(void *d, int c, size_t n) {
    uint8_t *p = d; while (n) p[--n] = (uint8_t)c; return d;
}
static void *pocsag_memcpy(void *d, const void *s, size_t n) {
    uint8_t *p = d; const uint8_t *q = s;
    while (n) { --n; p[n] = q[n]; } return d;
}

/* MODIF DEC-4.2 : alphanumérique = lettre OU chiffre */
static bool pocsag_is_alnum(unsigned char c) {
    return ((c | 32u) - 'a') < 26u || (c - '0') < 10u;
}

/* MODIF DEC-4.3 : FNV-1a sur capcode + fonction + texte */
static uint32_t pocsag_page_hash(uint32_t ric, unsigned func, const char *t, unsigned n)
{
    uint32_t h = 0x811C9DC5u;
    h = (h ^ (ric & 0xFFu)) * 0x01000193u;
    h = (h ^ ((ric >> 8) & 0xFFu)) * 0x01000193u;
    h = (h ^ ((ric >> 16) & 0xFFu)) * 0x01000193u;
    h = (h ^ ((ric >> 24) & 0xFFu)) * 0x01000193u;
    h = (h ^ (func & 0xFFu)) * 0x01000193u;
    for (unsigned i = 0; i < n; i++)
        h = (h ^ (uint8_t)t[i]) * 0x01000193u;
    return h | 1u;   /* jamais 0 : 0 = entrée libre */
}

static inline uint32_t pocsag_ticks_ms(void)
{
    return gGlobalSysTickCounter * 10u;
}

/* MODIF DEC-4.3 : true si page identique vue <= REPEAT_S ; sinon mémorise */
static bool pocsag_page_repeat(uint32_t hash)
{
    const uint32_t now_s = pocsag_ticks_ms() / 1000u;
    for (unsigned i = 0; i < SEEN_SLOTS; i++) {
        if (g_seen[i].hash == hash &&
            (uint32_t)(now_s - g_seen[i].at) <= REPEAT_S)
            return true;
    }
    /* remplace l'entrée la plus ancienne (ou la première libre) */
    unsigned oldest = 0;
    uint32_t oldest_dt = 0;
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

/* MODIF DEC-24 : nom d'un capcode, NULL si inconnu */
static const char *pocsag_name_of(uint32_t capcode)
{
    if (capcode == 0u) return NULL;
    for (unsigned i = 0; i < POCSAG_NAMES; i++) {
        if (g_names[i].capcode == capcode) return g_names[i].name;
    }
    return NULL;
}

/* ============================================================
 * Accès flash : noms de capcodes (MODIF DEC-24)
 * ============================================================ */
static void pocsag_names_load(void)
{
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
        /* validation : capcode 1..2 097 151, sinon libre */
        if (g_names[i].capcode == 0u || g_names[i].capcode > 2097151u)
            pocsag_memset(&g_names[i], 0, sizeof(pocsag_name_t));
    }
    g_names_dirty = false;
}

static void pocsag_names_flush(void)
{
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
 * Accès flash : en-tête et pages
 * ============================================================ */
static uint32_t pocsag_hdr_crc(const pocsag_hdr_t *h)
{
    uint32_t c = 0xA5A5A5A5u;
    c ^= (uint32_t)h->pool_head << 16;
    c ^= (uint32_t)h->count;
    c ^= (uint32_t)h->head << 8;
    return c;
}

static void pocsag_hdr_flush(void)
{
    if (!g_hdr_dirty) return;
    g_hdr.magic = POCSAG_META_MAGIC;
    g_hdr.crc   = pocsag_hdr_crc(&g_hdr);
    PY25Q16_WriteBuffer(POCSAG_META_FLASH_ADDR, &g_hdr, sizeof(g_hdr), false);
    g_hdr_dirty = false;
}

static void pocsag_hdr_load(void)
{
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

static uint16_t pocsag_phys(unsigned k)
{
    return (uint16_t)((g_hdr.head + k) % MAX_MSGS);
}

/* MODIF : validation q.len à la lecture (robustesse flash) */
static void pocsag_page_load(unsigned k, page_t *p)
{
    uint16_t phys = pocsag_phys(k);
    PY25Q16_ReadBuffer(POCSAG_PAGES_FLASH_ADDR + (uint32_t)phys * sizeof(page_t),
                       p, sizeof(page_t));
    if (p->len > MSG_MAX) p->len = MSG_MAX;   /* clamp */
}

static void pocsag_page_store_phys(uint16_t phys, const page_t *p)
{
    PY25Q16_WriteBuffer(POCSAG_PAGES_FLASH_ADDR + (uint32_t)phys * sizeof(page_t),
                        p, sizeof(page_t), false);
}

static void pocsag_cur_load(void)
{
    if (g_cur_valid || !g_hdr.count) return;
    if (g.cur >= g_hdr.count) g.cur = g_hdr.count - 1u;
    pocsag_page_load(g.cur, &g_cur_page);
    g_cur_valid = true;
}

/* ============================================================
 * Accès flash : pool froid (lecture/écriture contiguës, circulaire)
 * ============================================================ */
static void pocsag_pool_read(uint16_t off, char *dst, unsigned n)
{
    while (n) {
        unsigned chunk = n;
        if ((uint32_t)off + chunk > POCSAG_POOL_SIZE)
            chunk = (unsigned)(POCSAG_POOL_SIZE - off);
        PY25Q16_ReadBuffer(POCSAG_POOL_FLASH_ADDR + off, dst, chunk);
        dst += chunk; off = 0; n -= chunk;
    }
}

static void pocsag_pool_write(uint16_t off, const char *src, unsigned n)
{
    while (n) {
        unsigned chunk = n;
        if ((uint32_t)off + chunk > POCSAG_POOL_SIZE)
            chunk = (unsigned)(POCSAG_POOL_SIZE - off);
        PY25Q16_WriteBuffer(POCSAG_POOL_FLASH_ADDR + off, src, chunk, false);
        src += chunk; off = 0; n -= chunk;
    }
}

/* MODIF : KEY_2 n'efface plus 6 secteurs (usure flash). */
static void pocsag_flash_wipe(void)
{
    /* On réinitialise seulement l'en-tête : le pool et l'anneau se
     * réécrivent au fil des pages ; le contenu obsolète est ignoré
     * puisque count = 0. Économise 6 erase de 4 Ko à chaque KEY_2. */
    pocsag_memset(&g_hdr, 0, sizeof(g_hdr));
    g_hdr.magic = POCSAG_META_MAGIC;
    g_hdr_dirty = true;
    pocsag_hdr_flush();
    g.cur = 0;
    g_cur_valid = false;
    /* MODIF DEC-4.3 : l'anti-doublon est vidé aussi */
    pocsag_memset(g_seen, 0, sizeof(g_seen));
}

/* Alloue un nouveau segment dans le pool circulaire. Retourne l'offset alloué. */
static uint16_t pocsag_pool_alloc(unsigned n)
{
    if (n > POCSAG_POOL_SIZE) n = POCSAG_POOL_SIZE;  /* MODIF : garde-fou */
    if ((uint32_t)g_hdr.pool_head + n > POCSAG_POOL_SIZE)
        g_hdr.pool_head = 0;
    uint16_t off = g_hdr.pool_head;
    g_hdr.pool_head = (uint16_t)((off + n) % POCSAG_POOL_SIZE);
    return off;
}

/* ============================================================
 * Capture audio PA4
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

static void pocsag_afc_select_pa4(void)
{
    ADC1->SMPR3 = (g_afc.smpr3 & ~(7u << APP_AFC_SMP4_POS)) |
                  (((g_afc.smpr3 >> APP_AFC_SMP8_POS) & 7u) << APP_AFC_SMP4_POS);
    ADC1->SQR3  = (g_afc.sqr3 & ~0x1Fu) | APP_AFC_ADC_CH_PA4;
}
static void pocsag_afc_select_battery(void)
{
    ADC1->SQR3  = g_afc.sqr3;
    ADC1->SMPR3 = g_afc.smpr3;
}
static void pocsag_af_capture_open(void)
{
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
static uint16_t pocsag_af_capture_sample(void)
{
    ADC1->CR2 |= ADC_CR2_SWSTART | ADC_CR2_EXTTRIG;
    for (uint16_t n = 0; !(ADC1->SR & ADC_SR_EOC) && n < 2000u; n++) {}
    return (uint16_t)(ADC1->DR & 0x0FFFu);
}
static void pocsag_af_capture_close(void)
{
    if (!g_afc.open) return;
    g_afc.open = false;
    pocsag_afc_select_battery();
    DAC1->CR      = g_afc.dac;
    DAC1->DHR12R1 = g_afc.dhr;
    RCC->APBENR1  = g_afc.rcc;
    GPIOA->MODER  = g_afc.moder;
}
static bool pocsag_afc_yield_adc(void)
{
    if (!g_afc.open) return false;
    pocsag_afc_select_battery();
    return true;
}
static void pocsag_afc_resume_adc(void) { pocsag_afc_select_pa4(); }

/* ============================================================
 * Compteur 48 MHz
 * ============================================================ */
#define APP_CYC_HZ                 48000000u
#define APP_CYC_DIAGNOSTIC_WRAP_S  10u
#define APP_CYC_DIAGNOSTIC_START \
    (0u - APP_CYC_HZ * APP_CYC_DIAGNOSTIC_WRAP_S)
static uint32_t g_cyc_base;

static uint32_t pocsag_cycles_raw(void)
{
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
static uint32_t pocsag_cycles_48mhz(void)
{
    return pocsag_cycles_raw() + g_cyc_base;
}

/* ============================================================
 * Accès matériel
 * ============================================================ */


static uint16_t pocsag_read_rssi(void)
{
    return (uint16_t)(BK4819_ReadRegister((BK4819_REGISTER_t)REG_67) & 0x01FFu);
}

/* ============================================================
 * Scan (canaux de la scanlist relus à la volée)
 * ============================================================ */
static uint32_t pocsag_channel_freq(uint16_t ch)
{
    uint32_t freq = 0;
    PY25Q16_ReadBuffer(ADRESS_CHANNELS + (uint32_t)ch * 16,
                       &freq, sizeof(freq));
    if (freq == 0xFFFFFFFFu) return 0u;
    if (freq < 1400000u || freq > 116000000u) return 0u;
    return freq;
}

static bool pocsag_name_match(const char *n, const char *name)
{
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
static int8_t pocsag_find_scanlist(const char *name)
{
    for (uint8_t i = 0; i < MR_CHANNELS_LIST; i++)
        if (pocsag_name_match(gListName[i], name)) return (int8_t)i;
    return -1;
}
static bool pocsag_channel_in_list(uint16_t ch, int8_t listIdx)
{
    ChannelAttributes_t att;
    MR_LoadChannelAttributesFromFlash(ch, &att);
    return (int8_t)(att.scanlist - 1) == listIdx;
}

/* MODIF : charge les canaux dans le cache RAM g_chanFreq */
static uint16_t pocsag_load_channels(int8_t listIdx, bool *truncated)
{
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

/* MODIF : utilise le cache RAM (plus de relecture flash) */
static uint32_t pocsag_channel_freq_at(int8_t listIdx, uint16_t idx)
{
    (void)listIdx;
    if (idx >= g_chanCount) return 0u;
    return g_chanFreq[idx];
}

/* ============================================================
 * Décodage (app POCSAG RX, inchangé + comptage BCH)
 * ============================================================ */
static bool preferAlpha(const sl_t *m, unsigned nn){
    if(m->func != FUNC_NUMERIC || m->alen < AUTO_MIN_ALPHA) return false;
    int score = -(int)m->actrl * 8, letters = 0;
    unsigned spaces = 0, words = 0, run = 0;
    for(unsigned i = 0; i < m->alen; i++){
        unsigned ch = (uint8_t)m->atext[i];
        if(ch == GAP) continue;
        if((ch | 32u) - 'a' < 26u){ score += 3; letters++; run++; continue; }
        if(run >= 2u) words++;
        run = 0;
        if(ch == ' '){ score++; spaces++; }
        else return false;
    }
    if(run >= 2u) words++;
    for(unsigned i = 0; i < nn; i++){
        unsigned ch = (uint8_t)m->text[i];
        if(ch == GAP) continue;
        if(ch - '0' < 10u) score -= 2;
        else if(ch == ' ' || ch == '-') score--;
        else score += 4;
    }
    return (unsigned)letters >= AUTO_MIN_LETTERS && spaces >= 2u && words >= 3u &&
           (unsigned)letters * 3u >= m->alen * 2u && score >= AUTO_MARGIN;
}

static void closePage(sl_t *m){
    if(!m->has) return;
    m->has = 0;
    unsigned nn = m->len;
    while(nn && m->text[nn - 1u] == ' ') nn--;
    m->alpha = (uint8_t)preferAlpha(m, nn);
    if(m->alpha){
        pocsag_memcpy(m->text, m->atext, m->alen);
        m->len = m->alen;
    }

    const uint8_t *t = (const uint8_t *)m->text;
    unsigned n = m->len, gaps = 0;
    while(n && (t[n - 1u] == GAP || (m->func == FUNC_NUMERIC && t[n - 1u] == ' ')))
        n--;
    for(unsigned i = 0; i < n; i++) gaps += (t[i] == GAP);

    if (g.filterOn) {
        if(m->func == FUNC_NUMERIC && n > 0u && !m->alpha)
            return;
        /* MODIF DEC-4.2 : tone-only gardé si capcode filtré/nommé */
        bool named  = (pocsag_name_of(m->ric) != NULL);
        bool filt   = (g_capFilter != 0u && m->ric == g_capFilter);
        if (n == 0u && !named && !filt)
            return;
        if(n > 0u && n < POCSAG_MIN_MSG_LEN) return;
        if(2u * gaps > n) return;
        if(m->nBad + m->nFixed > 16u && m->nFixed * 2u > m->nBad + m->nFixed)
            return;

        /* MODIF DEC-4.2 : au moins un alphanumérique (lettre OU chiffre) */
        unsigned alnum = 0;
        for (unsigned i = 0; i < n; i++) {
            unsigned ch = (uint8_t)t[i];
            if (ch == GAP) continue;
            if (pocsag_is_alnum((unsigned char)ch)) alnum++;
        }
        if (n > 0u && alnum == 0u) return;
    }

    /* MODIF DEC-4.3 : anti-doublon avant écriture flash */
    {
        uint32_t h = pocsag_page_hash(m->ric, m->func, m->text, n);
        if (pocsag_page_repeat(h)) {
            /* répétition : ni toast, ni compteur, ni flash */
            return;
        }
    }

    g.redraw |= REDRAW_FRAME;
    int8_t listIdx = pocsag_find_scanlist(POCSAG_LIST_NAME);
    if (listIdx >= 0) {
        for (uint16_t k = 0; k < g.nCh && k < 32u; k++) {
            if (pocsag_channel_freq_at(listIdx, k) == g.current_freq) {
                g.msgChMask |= (1u << k);
                break;
            }
        }
    }
    for(unsigned j = 0; j < g_hdr.count && j < 8u; j++){
        page_t q;
        pocsag_page_load(j, &q);   /* q.len clampé */
        if(q.ric != m->ric || PAGE_GET_FUNC(&q) != m->func) continue;

        unsigned out_len = (q.len > n) ? q.len : n;
        if (out_len > MSG_MAX) out_len = MSG_MAX;   /* MODIF : garde-fou */

        for (unsigned i = 0; i < out_len; i++) {
            if (i < n)
                s_merged[i] = ((uint8_t)t[i] == GAP) ? '?' : (char)t[i];
            else
                s_merged[i] = '?';
        }

        unsigned rn = (q.len < out_len) ? q.len : out_len;
        pocsag_pool_read(q.offset, s_old, rn);
        for (unsigned i = 0; i < rn; i++) {
            if (s_old[i] != '?' && (uint8_t)s_old[i] != GAP) {
                if (i >= n || s_merged[i] == '?')
                    s_merged[i] = s_old[i];
            }
        }

        if (PAGE_GET_ALPHA(&q) != m->alpha && !m->alpha) return;
        if (m->alpha) page_set_alpha(&q, 1);

        uint16_t new_off = pocsag_pool_alloc(out_len);
        pocsag_pool_write(new_off, s_merged, out_len);
        q.offset = new_off;
        q.len = (uint16_t)out_len;
        /* MODIF DEC-4.5 : flag page longue */
        page_set_long(&q, (out_len > PART_TEXT) ? 1u : 0u);
        pocsag_page_store_phys(pocsag_phys(j), &q);
        g_hdr_dirty = true;
        pocsag_hdr_flush();
        if (j == 0) g_cur_valid = false;
        return;
    }

    uint16_t current_offset = pocsag_pool_alloc(n);
    for(unsigned i = 0; i < n; i++)
        g_pool_ram[i] = ((uint8_t)t[i] == GAP) ? '?' : (char)t[i];
    pocsag_pool_write(current_offset, g_pool_ram, n);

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
    /* MODIF DEC-4.5 : flag page longue */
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

static unsigned ones(uint32_t v){
    unsigned n = 0;
    for(; v; v &= v - 1u) n++;
    return n;
}
static uint32_t syndrome(uint32_t cw){
    uint32_t r = cw >> 1;
    for(unsigned i = 30; i >= 10u; i--) if(r & (1u << i)) r ^= GEN << (i - 10u);
    return r;
}
static unsigned fix(uint32_t *pcw){
    uint32_t cw = *pcw, s = syndrome(cw);
    unsigned q = 1;
    if(s){
        uint32_t t = 1;
        unsigned i = 1;
        while(t != s){
            t <<= 1;
            if(t & 0x400u) t ^= GEN;
            if(++i > 31u) return 0;
        }
        cw ^= 1u << i;
        q = 2;
    }
    if(ones(cw) & 1u){
        if(s) return 0;
        cw ^= 1u;
        q = 2;
    }
    *pcw = cw;
    return q;
}

static const char NUMERIC[16] = {'0','1','2','3','4','5','6','7','8','9','*','U',' ','-',')','('};

static void addc(sl_t *m, unsigned ch){
    if(m->len < MSG_MAX) m->text[m->len++] = (char)ch;
}
static void adda(sl_t *m, unsigned ch){
    if(m->alen < MSG_MAX) m->atext[m->alen++] = (char)ch;
}
static void codeword(sl_t *m, uint32_t cw){
    unsigned good = fix(&cw);
        unsigned n = m->func == FUNC_NUMERIC ? 4u : 7u;
    if(!good || cw + 1u < 2u){
        m->nBad++;
        if(!m->has) return;
        if(++m->badrun >= BAD_RUN){ closePage(m); return; }
        unsigned left = m->na + 20u;
        for(; left >= n; left -= n) addc(m, GAP);
        m->na = (uint8_t)left;
        m->acc = 0;
        m->taint = left != 0u;
        if(m->func == FUNC_NUMERIC){
            left = m->ana + 20u;
            for(; left >= 7u; left -= 7u) adda(m, GAP);
            m->ana = (uint8_t)left;
            m->aacc = 0;
            m->ataint = left != 0u;
        }
        return;
    }
    if(good == 2u) m->nFixed++;
    m->ok++;
    m->live = 1;
    if(cw == IDLE){ closePage(m); return; }
    if(cw >> 31){
        if(!m->has) return;
        m->badrun = 0;
        for(unsigned i = 30; i > 10u; i--){
            unsigned bit = (cw >> i) & 1u;
            m->acc |= (uint8_t)(bit << m->na);
            if(++m->na == n){
                unsigned ch = m->acc;
                if(n == 4u) ch = (uint8_t)NUMERIC[ch];
                if(m->taint) addc(m, GAP);
                else if(ch - 32u < 95u) addc(m, ch);
                m->taint = 0;
                m->acc = m->na = 0;
            }
            if(m->func == FUNC_NUMERIC){
                m->aacc |= (uint8_t)(bit << m->ana);
                if(++m->ana == 7u){
                    unsigned ch = m->aacc;
                    if(m->ataint) adda(m, GAP);
                    else if(ch - 32u < 95u) adda(m, ch);
                    else if(m->actrl < 255u) m->actrl++;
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
static void seqBit(sl_t *m, uint32_t b){
    uint32_t sr = (m->sr << 1) | b;
    m->sr = sr;
    if(m->word == HUNT){
        unsigned e = ones(sr ^ SYNC);
        if(e <= SYNC_ERR || e >= 32u - SYNC_ERR){
            m->inv = e > 16u ? 0xFFFFFFFFu : 0u;
            m->word = 0;
            m->nb = 0;
            g.nSync++;
        }
        return;
    }
    if(++m->nb < 32u) return;
    m->nb = 0;
    uint32_t cw = sr ^ m->inv;
    if(m->word == BATCH_WORDS){
        if(ones(cw ^ SYNC) <= SYNC_ERR || (m->excuse && m->live)) m->word = 0;
        else { closePage(m); m->word = HUNT; }
        m->excuse = m->live = 0;
        return;
    }
    codeword(m, cw);
    m->word++;
}
static void slice(sl_t *m, int32_t y){
    int32_t a = y < 0 ? -y : y;
    if(a > m->amp) m->amp += (a - m->amp) >> 2;
    else m->amp -= m->amp >> 10;
    int32_t t = (m->amp * m->num) >> 3;
    int32_t r = m->rprev;
    if(y > t) r = 1;
    else if(y < -t) r = -1;
    m->phase += m->step;
    if((r > 0) != (m->rprev > 0)) m->phase += (32768 + (m->step >> 1) - m->phase) >> PLL_SHIFT;
    m->rprev = r;
    if(m->phase >= 65536){
        m->phase -= 65536;
        seqBit(m, r <= 0);
    }
}

/* ============================================================
 * Affichage
 * ============================================================ */
static void printFreq(char *s, uint32_t f)
{
    sprintf(s, "%u.%05u", (unsigned)(f / 100000u), (unsigned)(f % 100000u));
}

/* MODIF : validation de la fréquence lue en flash */
static bool pocsag_freq_valid(uint32_t f)
{
    return f >= 1400000u && f <= 116000000u;
}

/* LED : 1 s allumée / 5 s en scan, flash 250 ms / 1 s si non lu. */
static void ledTick(void)
{
    const uint32_t now = pocsag_ticks_ms();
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
        if(g.hasUnread) BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, true);
        else BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, true);
        g.ledNextMs = now + (g.hasUnread ? LED_ON_UNREAD_MS : LED_ON_SCAN_MS);
    }
}

extern void SETTINGS_FetchChannelName(char *s, const uint16_t channel);

static void pocsag_channel_name_at(int8_t listIdx, uint16_t idx, char *dst, size_t maxLen)
{
    (void)listIdx;
    if (idx >= g_chanCount) { if (maxLen) dst[0] = '\0'; return; }
    /* retrouve le n° de canal physique correspondant au cache */
    uint16_t n = 0;
    char buf[12];
    for (uint16_t ch = MR_CHANNEL_FIRST; ch <= MR_CHANNEL_LAST; ch++) {
        uint32_t freq = pocsag_channel_freq(ch);
        if (freq && pocsag_channel_in_list(ch, pocsag_find_scanlist(POCSAG_LIST_NAME))) {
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
    if (maxLen) dst[0] = '\0';
}

void RemoveTrailZeros(char *s)
{
    char *decimal = strchr(s, '.');
    if (decimal == NULL) return;
    char *end = s + strlen(s);
    while (end > decimal + 1 && end[-1] == '0') *--end = '\0';
    if (end > decimal && end[-1] == '.') *--end = '\0';
}

static void pocsag_channel_label_at(int8_t listIdx, uint16_t idx, char *dst, size_t maxLen)
{
    if (idx >= g_chanCount) { if (maxLen) dst[0] = '\0'; return; }
    if (g.showNames) {
        pocsag_channel_name_at(listIdx, idx, dst, maxLen);
    } else {
        uint32_t freq = g_chanFreq[idx];
        sprintf(dst, "%u.%05u", (unsigned)(freq / 100000u),
                (unsigned)(freq % 100000u));
        RemoveTrailZeros(dst);
    }
}

/* Récupère le nom du canal (ou la fréquence) associé à une fréquence donnée. */
static void pocsag_get_channel_label_for_freq(uint32_t freq, char *dst, size_t maxLen)
{
    int8_t listIdx = pocsag_find_scanlist(POCSAG_LIST_NAME);
    if (listIdx >= 0) {
        for (uint16_t ch = MR_CHANNEL_FIRST; ch <= MR_CHANNEL_LAST; ch++) {
            uint32_t f = pocsag_channel_freq(ch);
            if (f && pocsag_channel_in_list(ch, listIdx)) {
                if (f == freq) {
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
    }
    /* Fallback : fréquence */
    if (!pocsag_freq_valid(freq)) {
        if (maxLen) dst[0] = '\0';
        return;
    }
    sprintf(dst, "%u.%05u", (unsigned)(freq / 100000u), (unsigned)(freq % 100000u));
}

__attribute__((noinline))
static void draw(void)
{
    char s1[6]  __attribute__((aligned(4)));
    char s2[64] __attribute__((aligned(4)));
    unsigned lim = 0;

    UI_DisplayClear();
    UI_StatusClear();

    pocsag_cur_load();
    const page_t *p = &g_cur_page;

    /* ---- Barre de statut ---- */
    if (g_hdr.count && !g.showScan) {
        /* Fréquence et vitesse (512 ou 1200) affichées en négatif dans la barre de statut */
        char freqStr[24];
        char fBuf[16];
        if (pocsag_freq_valid(p->freq))
            printFreq(fBuf, p->freq);
        else
            strcpy(fBuf, "---.-----");
        unsigned baud = PAGE_GET_BAUD(p) ? BAUD_512 : BAUD_1200;
        snprintf(freqStr, sizeof(freqStr), "%s %u", fBuf, baud);
        UI_PrintStringSmallBold(freqStr, 0, 0, 0xFF);
    } else if (!g.showScan) {
        char r[20];
        sprintf(r, "R%u/%u", g.lastRssi, (unsigned)g.rssiFloor + POCSAG_RSSI_SKIP_MARGIN);
        GUI_DisplaySmallest(r, 60, 0, true, true);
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
        /* MODIF DEC-24 : nom du capcode prioritaire sur le RIC / le canal */
        char label[16];
        const char *capName = pocsag_name_of(p->ric);
        if (g.cw) {
            snprintf(label, sizeof(label), "%lu", (unsigned long)p->ric);
        } else if (capName != NULL) {
            strncpy(label, capName, sizeof(label) - 1u);
            label[sizeof(label) - 1u] = '\0';
        } else {
            pocsag_get_channel_label_for_freq(p->freq, label, sizeof(label));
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
        bool hasMoreAfter = false;

        for (unsigned i = 0; i < p->len; i += w, rows++) {
            unsigned n = p->len - i;
            unsigned r = rows - g.top;
            if (n > w) n = w;

            unsigned rd = 0;
            while (rd < n) {
                uint16_t off = (uint16_t)((p->offset + i + rd) % POCSAG_POOL_SIZE);
                unsigned chunk = n - rd;
                if ((uint32_t)off + chunk > POCSAG_POOL_SIZE)
                    chunk = (unsigned)(POCSAG_POOL_SIZE - off);
                pocsag_pool_read(off, s2 + rd, chunk);
                rd += chunk;
            }

            for (unsigned j = 0; j < n; j++)
                if ((uint8_t)s2[j] == GAP) s2[j] = '?';

            /* Indique '>' à la fin de la dernière ligne visible s'il reste du texte après */
            if (r == maxRows - 1u && (i + n < p->len)) {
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

        if (rows > (unsigned)g.top + maxRows) {
            hasMoreAfter = true;
        }
        (void)hasMoreAfter;

        if (!g.cw && rows > ROWS)
            lim = rows - ROWS;
    } else if (g.showScan) {
        /* Écran SCAN */
        sprintf(s2, "SCAN %uCH %s", g.nCh, g.filterOn ? "FIL" : "RAW");
        UI_PrintStringSmallBold(s2, 0, 0, 0xFF);

        /* Noms des canaux ou fréquences sur 2 colonnes (x = 0 et 127) */
        int8_t listIdx = pocsag_find_scanlist(POCSAG_LIST_NAME);
        if (listIdx >= 0) {
            static const uint8_t colX[2] = { 0u, 127u };
            const uint16_t maxCells = 14u; /* 2 colonnes × 7 lignes */
            uint16_t startIdx = 0;

            if (g.nCh > maxCells) {
                uint16_t curPos = 0;
                for (uint16_t k = 0; k < g.nCh; k++) {
                    if (g_chanFreq[k] == g.current_freq) {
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
                if (idx < 32u && (g.msgChMask & (1u << idx))) {
                    size_t len = strlen(label);
                    if (len + 1u < sizeof(label)) {
                        label[len] = '>';
                        label[len + 1u] = '\0';
                    }
                }
                uint8_t col = (uint8_t)(cell / 7u);
                uint8_t row = (uint8_t)(cell % 7u);
                uint8_t y   = (uint8_t)(row);   /* ligne 0 réservée au bandeau SCAN */
                if (col == 0) {
                    UI_PrintStringSmallBold(label, colX[0], 0, y);
                } else {
                    UI_PrintStringSmallBoldRight(label, colX[1], y);
                }
                cell++;
            }
        }
    } else {
        /* g_hdr.count == 0 : pas de messages, on force l'écran SCAN */
        g.showScan = true;
        g.redraw |= REDRAW_ON;
    }

    g.lim = (uint8_t)lim;
}

static void handleKeys(void)
{
    const uint32_t now = pocsag_ticks_ms();
    uint8_t key = KEYBOARD_GetKey();

    if (key == KEY_INVALID) {
        if (g.keyDown) {
            if (!g.invalidAt) {
                g.invalidAt = now ? now : 1u;
            } else if ((uint32_t)(now - g.invalidAt) >= KEY_DEBOUNCE_MAX_MS) {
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

    /* ---- Touche EXIT ---- */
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

    /* ---- Touche UP/DOWN ---- */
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
            int nextTop = (int)g.top + d * 4;
            if (nextTop < 0) nextTop = 0;
            if (nextTop > (int)g.lim) nextTop = (int)g.lim;
            if ((uint8_t)nextTop != g.top) {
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

    /* ---- Touche 2 : effacer les pages ---- */
    if (key == KEY_2) {
        g.cur = 0; g.nOk = 0; g.top = 0;
        g.nSync = 0; g.nHits = 0; g.nWords = 0;
        g.msgChMask = 0;
        for (unsigned k = 0; k < NSL; k++) g_sl[k].ok = 0;
        g.hasUnread = false;
        pocsag_flash_wipe();   /* MODIF : n'efface plus 6 secteurs */
        g.showScan = true;
        g.redraw |= REDRAW_ON;
        return;
    }

    /* ---- Touche * ---- */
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

    /* ---- Touche 1 : audio ---- */
    if (key == KEY_1) {
        g.audioOn ^= 1u;
        if (g.audioOn) {
            GPIO_EnableAudioPath();
            BK4819_SetAF(BK4819_AF_FM);
        } else {
            GPIO_DisableAudioPath();
            BK4819_SetAF(BK4819_AF_MUTE);
        }
        g.redraw |= REDRAW_ON;
        return;
    }

    /* ---- Touche 4 : filtrage des messages ---- */
    if (key == KEY_4) {
        g.filterOn ^= 1u;
        g.redraw |= REDRAW_ON;
        return;
    }
}

static void backlightTick(void){
    BACKLIGHT_Update();
    if (gNextTimeslice_500ms) {
        gNextTimeslice_500ms = false;
        if (gBacklightCountdown_500ms > 0) --gBacklightCountdown_500ms;
        if (gEeprom.BACKLIGHT_TIME < 61 && gBacklightCountdown_500ms == 0) BACKLIGHT_TurnOff();
    }
}

/* houseSlow : LED + backlight, appelé toutes les ~20 ms */
static void houseSlow(void){
    ledTick();
    backlightTick();
}

/* house : rafraîchissement écran, appelé hors acquisition */
static void house(void){
    handleKeys();
    ledTick();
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

/* Attente scrutable pendant POCSAG_SETTLE_MS (remplace SYSTEM_DelayMs). */
static void pocsag_settle(void){
    const uint32_t t0 = pocsag_ticks_ms();
    while ((uint32_t)(pocsag_ticks_ms() - t0) < POCSAG_SETTLE_MS) {
        handleKeys();
        if (g_pocsagScanStop) return;
    }
}

/* ============================================================
 * Écoute d'un canal
 * ============================================================ */

static uint16_t listen(uint32_t dwell_ms, uint16_t *out_baud){
    sl_t *sl = g_sl;
    int32_t box4[4] = {0, 0, 0, 0}, sum4 = 0, dc = (int32_t)(BIAS_CODE << 4);
    unsigned bi = 0;
    pocsag_memset(sl, 0, sizeof(g_sl));
    const uint16_t baudA = g.baud;
    const uint16_t baudB = (g.baud == BAUD_512) ? BAUD_1200 : BAUD_512;
    for (unsigned k = 0; k < NSL_DUAL; k++) {
        sl_t *m = &sl[k];
        m->num = (uint8_t)(2u + (k % NSL));
        m->word = HUNT;
        const uint16_t b = (k < NSL) ? baudA : baudB;
        m->step = (b == BAUD_512) ? STEP_512 : STEP_1200;
        m->dup  = (b == BAUD_512) ? DUP_512  : DUP_1200;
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
    uint16_t keyCnt = 0;              /* scrutation clavier rapide */
    uint16_t lockedBaud = 0;

    g.busyFor = 0;

    while (!g_pocsagScanStop) {
        while ((int32_t)(pocsag_cycles_48mhz() - next) < 0) {
            /* Scrutation clavier dans l'attente active du prochain échantillon.
             * Un handleKeys() complet est plus léger que pocsag_af_capture_sample(),
             * donc le budget 48 MHz reste largement respecté. On limite la fréquence
             * via un compteur local pour ne pas saturer le bus clavier. */
            if (++keyCnt >= KEY_SCAN_EVERY) {
                keyCnt = 0;
                handleKeys();
                if (g_pocsagScanStop) break;
            }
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

        const uint16_t refBaud = lockedBaud ? lockedBaud : BAUD_1200;
        const unsigned refIdx = (refBaud == BAUD_512)
            ? ((baudA == BAUD_512) ? 0u : NSL)
            : ((baudA == BAUD_1200) ? 0u : NSL);
        int32_t before = sl[refIdx].rprev;

        for (unsigned k = 0; k < NSL_DUAL; k++) slice(&sl[k], sum4);

        if (run < 255u) run++;
        if (sl[refIdx].rprev != before) {
            if (refBaud == BAUD_1200) {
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

        /* LED + backlight à ~20 ms (lent) */
        if (++cnt >= HOUSE_EVERY) {
            cnt = 0;
            houseSlow();
        }

        /* draw() seulement si une touche a marqué g.redraw.
         * On le fait hors de l'attente active pour ne pas perturber
         * l'échantillonnage audio, mais l'utilisateur vient d'appuyer :
         * une micro-coupure est acceptable. */
        if (g.redraw) {
            g.redraw = 0;
            g.refresh = 0;
            draw();
            ST7565_BlitStatusLine();
            ST7565_BlitFullScreen();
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

        bool inBatch = false;
        for (unsigned k = 0; k < NSL_DUAL; k++)
            if (sl[k].word != HUNT) inBatch = true;
        if (inBatch) lastBatch = g.n;

        const uint32_t elapsed = g.n - start;
        if (!active) {
            if (g.nSync != sync0 ||
                (good >= POCSAG_LOCK_GOOD && bad * POCSAG_LOCK_RATIO <= good)) {
                active = true;
                g.nHits++;
                lastBatch = g.n;
            } else if (elapsed >= MS_SAMPLES(dwell_ms)) {
                g.lastGood = good; g.lastBad = bad; g.lastQ = q;
                if (out_baud) *out_baud = 0;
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

    for (unsigned k = 0; k < NSL_DUAL; k++) {
        closePage(&sl[k]);
        g.nWords += sl[k].ok;
    }
    if (out_baud) *out_baud = lockedBaud;
    return lockedBaud;
}

/* ============================================================
 * Accord rapide
 * ============================================================ */
static uint16_t g_rx30;

static void pocsag_tune(uint32_t f)
{
    BK4819_SetFrequency(f);
    BK4819_PickRXFilterPathBasedOnFrequency(f);
    BK4819_WriteRegister(BK4819_REG_30, 0x200);
    BK4819_WriteRegister(BK4819_REG_30, g_rx30);
}

/* ============================================================
 * APP_RunPocsagScan
 * ============================================================ */
void APP_RunPocsagScan(void)
{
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
    /* MODIF DEC-24 : charge les noms de capcodes */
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
    BK4819_SetAF(BK4819_AF_FM);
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
    g.filterOn = true;   /* filtrage actif par défaut */
    g.led = 0;
    g.ledNextMs = pocsag_ticks_ms() + LED_ON_SCAN_MS;
    g.showScan = true;   /* démarrer sur l'écran SCAN */
    /* MODIF DEC-4.3 : vide l'anti-doublon au démarrage */
    pocsag_memset(g_seen, 0, sizeof(g_seen));

    uint32_t tuned = first_freq;
    pocsag_settle();   /* remplace SYSTEM_DelayMs(POCSAG_SETTLE_MS) */

    for (uint16_t i = 0; !g_pocsagScanStop; i = (uint16_t)((i + 1u) % g.nCh)) {
        /* MODIF : recharge le cache seulement si la liste a pu changer */
        uint16_t oldN = g.nCh;
        g.nCh = pocsag_load_channels(listIdx, NULL);
        if (!g.nCh) { i = 0; SYSTEM_DelayMs(50); continue; }
        if (i >= g.nCh) i = 0;
        (void)oldN;

        uint32_t freq = pocsag_channel_freq_at(listIdx, i);
        if (!freq) continue;

        g.current_freq = freq;
        if (g.current_freq != tuned) {
            tuned = g.current_freq;
            pocsag_tune(tuned);
            pocsag_settle();   /* remplace SYSTEM_DelayMs(POCSAG_SETTLE_MS) */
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
            /* houseSlow au lieu de houseLight : le clavier est déjà scruté
             * à ~3.3 ms en listen(), mais ici on est hors listen().
             * On garde handleKeys via house() pour rafraîchir l'écran. */
            house();
            continue;
        }

        uint32_t dwell = POCSAG_DWELL_MIN_MS;
        if (rssi > (uint16_t)g.rssiFloor + 2u * POCSAG_RSSI_SKIP_MARGIN)
            dwell = POCSAG_DWELL_MAX_MS;

        const uint16_t before = g.nOk;
        uint16_t detected = 0;
        listen(dwell, &detected);
        if (detected) g.baud = detected;
        if (g.nOk != before) {
            g.cur = 0; g.top = 0;
            g_cur_valid = false;
            g.led = 0;
            g.showScan = false;
            g.redraw |= REDRAW_FRAME;
        }
        house();
    }

    if (!g.audioOn) GPIO_DisableAudioPath();
    BK4819_SetAF(g.audioOn ? BK4819_AF_FM : BK4819_AF_MUTE);
    pocsag_af_capture_close();
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_2B, r2b);
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_73, r73);
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_48, r48);
    BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, false);
    /* MODIF DEC-24 : flush des noms si modifiés (no-op sinon) */
    pocsag_names_flush();
    BACKLIGHT_TurnOn();
}

#endif /* ENABLE_POCSAG */