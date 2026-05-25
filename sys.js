/* ================================================================
   SYS.JS  v2.0
   Toyota Fortuner 2KD-FTV — System Data Renderer (Slide 2)

   JSON fields dari firmware (BLE SYS characteristic):
     spd = speed kmh (hall sensor)
     pt  = pitch deg        rl  = roll deg
     ep  = EPB engaged      hs  = HSA active
     hz  = hazard active    st  = EPB state (0-5)
     cur = motor current A
     ht  = HL motor temp    et  = EPB motor temp
     rd  = road type (0-5)
     ry  = relay anti-glare active
     lx  = LDR raw value
     u0-u3 = ultrasonic cm
     crc = CRC hex string
     tp  = TPMS psi [FL,FR,RL,RR]
     tt  = TPMS temp °C [FL,FR,RL,RR]
     aon = AC on            aof = AC off_state
     aat = AC auto          atl = AC temp (single zone)
     afn = AC fan speed     amd = AC mode
     ard = rear defrost     arc = recirc
     av  = AC data valid
   ================================================================ */

"use strict";

// ── DOM Cache — semua elemen Slide 2 ──
const SE = {};
[
    'dot-temp','dot-cur','dot-bsm','dot-epb',
    'pitval','rolval','horizon',
    'ldr','relay','roadbadge','crcv',
    'hltv','eptv','curv',
    'epbox','ept',
    'usmin','buzt','limu','limd',
    'p-sys','p-epb','p-hl',
    'car-arrow',
    'tp-fl','tp-fr','tp-rl','tp-rr',
    'tpp-fl','tpp-fr','tpp-rl','tpp-rr',
    'tpt-fl','tpt-fr','tpt-rl','tpt-rr',
    's0','s1','s2','s3','s4','s5',
    'sz-kid','sz-kib','sz-kd','sz-kb',
    'v-kid','v-kib','v-kd','v-kb',
    'b-kid','b-kib','b-kd','b-kb',
    'v-rtm2',
].forEach(id => { SE[id] = document.getElementById(id); });

SE.$states  = ['s0','s1','s2','s3','s4','s5'].map(id => SE[id]);
SE.$szEl    = ['sz-kid','sz-kib','sz-kd','sz-kb'].map(id => SE[id]);
SE.$szVal   = ['v-kid','v-kib','v-kd','v-kb'].map(id => SE[id]);
SE.$szBar   = ['b-kid','b-kib','b-kd','b-kb'].map(id => SE[id]);
SE.$tpBadge = ['tp-fl','tp-fr','tp-rl','tp-rr'].map(id => SE[id]);
SE.$tpPsi   = ['tpp-fl','tpp-fr','tpp-rl','tpp-rr'].map(id => SE[id]);
SE.$tpTemp  = ['tpt-fl','tpt-fr','tpt-rl','tpt-rr'].map(id => SE[id]);

// ── Konstanta ──
const ROAD_NAMES = ['SMOOTH','URBAN','ROUGH','OFF-ROAD','GRAVEL','TRACK'];
const ROAD_BG    = ['#100000','#001a0a','#1a1000','#1a0800','#1a0505','#100028'];
const ROAD_FG    = ['#EB0A1E','#00e88a','#d29922','#f0883e','#f85149','#a78bfa'];
const EPB_NAMES  = ['BOOT','SELF TEST','NORMAL','PREDICTIVE','DEGRADED','FAILSAFE'];
const TPMS_IDS   = ['fl','fr','rl','rr'];

// ── Helpers ──
const _cls = v => Math.max(0, Math.min(5, v));
function _ts(el, v)  { if (el) el.textContent = v; }
function _szClass(d) { return d <= 30 ? 'sz sz-danger' : d <= 100 ? 'sz sz-warn' : 'sz sz-ok'; }
function _szColor(d) { return d <= 30 ? '#f85149' : d <= 100 ? '#d29922' : '#00e88a'; }
function _szPct(d)   { return Math.round(100 - Math.max(2, Math.min(400, d)) / 4); }
function _tColor(t)  { return t > 75 ? '#f85149' : t > 55 ? '#d29922' : '#EB0A1E'; }

// ── Diff state ──
let _prevEpbState = -1;
let _prevEpbFs    = null;
let _prevRoad     = -1;
let _initDone     = false;

// ── One-time init setelah data SYS pertama masuk ──
function _sysInit() {
    // Aktifkan dot indicator
    ['dot-temp','dot-cur','dot-bsm','dot-epb'].forEach(id => {
        if (SE[id]) SE[id].classList.add('active');
    });
    // Runtime timer warna merah Toyota
    if (SE['v-rtm2']) {
        SE['v-rtm2'].style.color      = '#EB0A1E';
        SE['v-rtm2'].style.textShadow = '0 0 10px rgba(235,10,30,.4)';
    }
    // Car arrow warna
    if (SE['car-arrow']) {
        SE['car-arrow'].style.color  = '#EB0A1E';
        SE['car-arrow'].style.filter = 'drop-shadow(0 0 4px #EB0A1E)';
    }
}

// ================================================================
// RENDER SYS — dipanggil dari app.js via RAF scheduler
// ================================================================
function renderSYS(d) {
    if (!_initDone) { _initDone = true; _sysInit(); }

    // ── IMU Pitch & Roll ──
    _ts(SE['pitval'], d.pt.toFixed(1) + '°');
    if (SE['pitval']) SE['pitval'].style.color = '#EB0A1E';
    _ts(SE['rolval'], d.rl.toFixed(1) + '°');
    if (SE['rolval']) SE['rolval'].style.color = '#f0883e';

    // ── Horizon visual ──
    if (SE['horizon']) {
        const ty = Math.max(-12, Math.min(12, -d.pt * 1.5)).toFixed(0);
        const r  = Math.max(-40, Math.min(40,  d.pt * 2.5)).toFixed(0);
        SE['horizon'].style.transform = `translateY(${ty}px) rotate(${r}deg)`;
    }

    // ── Road Type (hanya update saat berubah) ──
    const rt = _cls(d.rd);
    if (rt !== _prevRoad) {
        _prevRoad = rt;
        const rb = SE['roadbadge'];
        if (rb) {
            rb.textContent = ROAD_NAMES[rt];
            rb.style.cssText =
                `background:${ROAD_BG[rt]};color:${ROAD_FG[rt]};` +
                `border:1px solid ${ROAD_FG[rt]};` +
                `padding:1px 6px;border-radius:10px;font-weight:bold;`;
        }
    }

    // ── Anti-Glare Relay ──
    const ir = d.ry === 1;
    _ts(SE['relay'], ir ? 'ON (AKTIF)' : 'OFF');
    if (SE['relay']) SE['relay'].style.color = ir ? '#f85149' : '#00e88a';
    _ts(SE['ldr'], Math.round(d.lx));

    // ── Motor Suhu ──
    _ts(SE['hltv'], d.ht.toFixed(1));
    if (SE['hltv']) SE['hltv'].style.color = _tColor(d.ht);
    _ts(SE['eptv'], d.et.toFixed(1));
    if (SE['eptv']) SE['eptv'].style.color = _tColor(d.et);

    // ── Motor Arus ──
    const cc = d.cur > 3.5 ? '#f85149' : d.cur > 2 ? '#d29922' : '#EB0A1E';
    _ts(SE['curv'], d.cur.toFixed(2));
    if (SE['curv']) SE['curv'].style.color = cc;
    _ts(SE['crcv'], d.crc);

    // ── Ultrasonic Distances ──
    const dist = [d.u0, d.u1, d.u2, d.u3];
    let minDist = 999;
    for (let i = 0; i < 4; i++) {
        const dv = dist[i];
        if (dv < minDist) minDist = dv;
        if (SE.$szEl[i])  SE.$szEl[i].className = _szClass(dv);
        _ts(SE.$szVal[i], dv);
        if (SE.$szBar[i]) {
            SE.$szBar[i].style.width      = _szPct(dv) + '%';
            SE.$szBar[i].style.background = _szColor(dv);
        }
    }

    // Jarak minimum + buzzer status
    const ue = SE['usmin'];
    _ts(ue, minDist + ' cm');
    if (ue) { ue.style.color = _szColor(minDist); ue.style.fontWeight = '700'; }

    const be = SE['buzt'];
    _ts(be, minDist <= 30 ? 'MENYALA TERUS' : minDist <= 100 ? 'BERKEDIP' : 'OFF');
    if (be) be.style.color = _szColor(minDist);

    // ── EPB State (hanya update saat berubah) ──
    const isFs  = d.st === 5;
    const isEng = d.ep === 1;
    const epbSt = isFs ? 5 : d.st;

    if (epbSt !== _prevEpbState || isFs !== _prevEpbFs) {
        _prevEpbState = epbSt;
        _prevEpbFs    = isFs;

        const bx  = SE['epbox'];
        const et2 = SE['ept'];
        if (bx) {
            if (isFs)       { bx.className = 'ebox efs';  _ts(et2, '⚠ FAILSAFE'); }
            else if (isEng) { bx.className = 'ebox eeng'; _ts(et2, '🔒 ENGAGED'); }
            else            { bx.className = 'ebox erel'; _ts(et2, '🔓 RELEASED'); }
        }
        // State badges
        SE.$states.forEach((el, i) => {
            if (el) el.className = 'sd' + (i === epbSt ? (isFs ? ' sx' : ' sa') : '');
        });
    }

    // ── Limit switch display ──
    const lu = SE['limu'], ld = SE['limd'];
    _ts(lu, isEng ? 'CLS' : 'OPN');
    if (lu) lu.style.color = isEng ? '#f85149' : '#5a4030';
    _ts(ld, !isEng ? 'CLS' : 'OPN');
    if (ld) ld.style.color = !isEng ? '#00e88a' : '#5a4030';

    // ── Status Pills ──
    const ps = SE['p-sys'];
    if (ps) { ps.className = 'pill ' + (isFs ? 'pr' : 'pg'); _ts(ps, '● ' + (isFs ? 'FAILSAFE' : 'SYSTEM OK')); }
    const pe = SE['p-epb'];
    if (pe) { pe.className = 'pill ' + (isFs ? 'pr' : 'pb'); _ts(pe, 'EPB: ' + EPB_NAMES[epbSt]); }
    const ph = SE['p-hl'];
    if (ph) { ph.className = 'pill ' + (ir ? 'py' : 'pg'); _ts(ph, 'HL: ' + (ir ? 'ANTI-GLARE' : 'ACTIVE')); }

    // ── TPMS Tire Badges ──
    // Alert: PSI < 32 atau temp > 65°C (Fortuner 265/65R17 normal ~35 PSI)
    if (d.tp && d.tt) {
        for (let i = 0; i < 4; i++) {
            const psi  = d.tp[i];
            const temp = d.tt[i];
            _ts(SE.$tpPsi[i],  psi);
            _ts(SE.$tpTemp[i], temp + '°C');
            const isAlert = psi > 0 && (psi < 32 || temp > 65);
            if (SE.$tpBadge[i]) {
                SE.$tpBadge[i].className =
                    'tpms-badge tp-' + TPMS_IDS[i] + (isAlert ? ' alert' : '');
                SE.$tpBadge[i].style.color =
                    (psi > 0 && !isAlert) ? '#00e88a' : '';
            }
        }
    }

    // ── Sync AC state dari SYS data ──
    acSyncFromBLE(d);
}
