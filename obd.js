/* ================================================================
   OBD.JS  v2.0
   Toyota Fortuner 2KD-FTV — OBD2 Data Renderer (Slide 1)

   JSON fields dari firmware (BLE OBD characteristic):
     s   = speed kph          r   = rpm
     c   = coolant °C         o   = oil temp °C
     i   = IAT °C             eg  = EGT °C
     l   = eng load %         t   = throttle %
     a   = accel ped %        m   = MAP kPa
     bt  = boost bar (VNT)    mf  = MAF g/s
     f   = fuel %             fr  = fuel rate L/h
     bv  = battery V          tq  = torque Nm
     tr  = torque ref Nm      dp  = smoke opacity %
     g   = gear est           ml  = MIL on
     dc  = DTC count          rt  = runtime s
     ss  = session s          av  = avg speed
     tk  = trip km            ok  = OBD connected
   ================================================================ */

"use strict";

// ── Build fuel segments ──
const _fuelCon = document.getElementById('fuel-segs');
for (let i = 0; i < 10; i++) {
    const s = document.createElement('div');
    s.className = 'fseg'; s.id = 'fs' + i;
    _fuelCon.appendChild(s);
}

// Warna segmen fuel
// 0-2 = merah (kritis) | 3-4 = orange (warning) | 5-9 = merah Toyota (normal)
const FUEL_COLOR = Array.from({ length: 10 }, (_, i) =>
    i < 3 ? '#f85149' : i < 5 ? '#f0883e' : '#EB0A1E'
);

// ── DOM Cache — semua elemen OBD ──
const OE = {};
[
    'v-spd','v-rpm','v-gear','v-maf','v-frt',
    'v-fuel','v-batt','v-bst',
    'v-load','v-thr','v-acc',
    'v-trqn','v-trqr','v-trqp',
    'v-dpf','v-rtm2','v-trip',
    'v-cool2','v-atf2','v-iat2',
    'v-egt2','v-maf2','v-bst2',
    'arc-spd','arc-rpm',
    'b-load','b-thr','b-acc',
    'b-bst','b-batt','b-trq','b-dpf',
    'b-cool2','b-atf2','b-iat2',
    'b-egt2','b-maf2','b-bst2',
    'bt-spd','bt-rpm','bt-bst',
    'bt-cool','bt-atf','bt-batt',
    'wl-cel','wl-tmp','wl-atf',
    'wl-fuel','wl-batt','wl-glow',
    'wl-dpfw','wl-egt',
].forEach(id => { OE[id] = document.getElementById(id); });

OE.$fsegs = Array.from({ length: 10 }, (_, i) =>
    document.getElementById('fs' + i));

OE.$wl = {
    cel:  OE['wl-cel'],  tmp:  OE['wl-tmp'],
    atf:  OE['wl-atf'],  fuel: OE['wl-fuel'],
    batt: OE['wl-batt'], glow: OE['wl-glow'],
    dpfw: OE['wl-dpfw'], egt:  OE['wl-egt'],
};

// ── Helpers ──
const _cl = (v, a, b) => Math.max(a, Math.min(b, v));
function _t(el, v)   { if (el) el.textContent = v; }
function _h(el, v)   { if (el) el.innerHTML   = v; }
function _b(el, p)   { if (el) el.style.width = _cl(p, 0, 100) + '%'; }
function _arc(el, val, max, len) {
    if (el) el.style.strokeDashoffset = len - _cl(val / max, 0, 1) * len;
}
function _warn(el, cls) {
    if (el) el.className = 'wl' + (cls ? ' on ' + cls : '');
}

// ── Diff state (hindari DOM write yang tidak perlu) ──
let _prevFuelSeg  = -1;
let _prevRpmHigh  = null;
let _prevRtm      = -1;

// ================================================================
// RENDER OBD — dipanggil dari app.js via RAF scheduler
// ================================================================
function renderOBD(d) {

    // ── Speed ──
    const spd = Math.round(d.s);
    _t(OE['v-spd'],  spd);
    _t(OE['bt-spd'], spd + ' km/h');
    _arc(OE['arc-spd'], d.s, 220, 400.5);

    // ── RPM — 2KD-FTV max 4500 ──
    const rpm = Math.round(d.r);
    _t(OE['v-rpm'],  rpm);
    _t(OE['bt-rpm'], rpm);
    _arc(OE['arc-rpm'], d.r, 4500, 320.4);

    // Redline 2KD-FTV ~4200 rpm → arc berubah merah
    const rh = d.r > 4200;
    if (rh !== _prevRpmHigh) {
        _prevRpmHigh = rh;
        OE['arc-rpm'].style.stroke = rh ? '#ff2222' : '#EB0A1E';
    }

    // ── Gear ──
    _t(OE['v-gear'], d.g > 0 ? d.g : 'N');

    // ── Load / Throttle / Accel ──
    _t(OE['v-load'], Math.round(d.l) + '%'); _b(OE['b-load'], d.l);
    _t(OE['v-thr'],  Math.round(d.t) + '%'); _b(OE['b-thr'],  d.t);
    _t(OE['v-acc'],  Math.round(d.a) + '%'); _b(OE['b-acc'],  d.a);

    // ── VNT Boost — max 2.0 bar ──
    const bst = d.bt.toFixed(2);
    _t(OE['v-bst'],    bst + ' bar');
    _t(OE['bt-bst'],   bst + ' bar');
    _b(OE['b-bst'],    d.bt / 2.0 * 100);

    // ── Battery ──
    const bv = d.bv.toFixed(1);
    _t(OE['v-batt'],  bv + ' V');
    _t(OE['bt-batt'], bv + ' V');
    _b(OE['b-batt'],  (d.bv - 10) / 5 * 100);

    // ── MAF & Fuel Rate ──
    _h(OE['v-maf'], d.mf.toFixed(1) + ' <span class="mu">g/s</span>');
    _h(OE['v-frt'], d.fr.toFixed(1) + ' <span class="mu">L/h</span>');

    // ── Raw Data Tiles ──
    _h(OE['v-cool2'], Math.round(d.c)  + '<span class="mu">°C</span>');
    _h(OE['v-atf2'],  Math.round(d.o)  + '<span class="mu">°C</span>');
    _h(OE['v-iat2'],  Math.round(d.i)  + '<span class="mu">°C</span>');
    _h(OE['v-egt2'],  Math.round(d.eg) + '<span class="mu">°C</span>');
    _h(OE['v-maf2'],  d.mf.toFixed(1)  + '<span class="mu">g/s</span>');
    _h(OE['v-bst2'],  d.bt.toFixed(2)  + '<span class="mu">bar</span>');

    // Bar tiles
    _b(OE['b-cool2'], d.c  / 120 * 100);
    _b(OE['b-atf2'],  (d.o - 40) / 110 * 100);
    _b(OE['b-iat2'],  (d.i + 10) / 70  * 100);
    _b(OE['b-egt2'],  d.eg / 800 * 100);
    _b(OE['b-maf2'],  d.mf / 150 * 100);
    _b(OE['b-bst2'],  d.bt / 2.0 * 100);

    // ── Footer bar temps ──
    _t(OE['bt-cool'], Math.round(d.c) + ' °C');
    _t(OE['bt-atf'],  Math.round(d.o) + ' °C');

    // ── Fuel Segments ──
    _t(OE['v-fuel'], Math.round(d.f) + '%');
    const fc = Math.round(d.f / 10);
    if (fc !== _prevFuelSeg) {
        _prevFuelSeg = fc;
        for (let i = 0; i < 10; i++) {
            OE.$fsegs[i].style.background =
                i < fc ? FUEL_COLOR[i] : 'var(--dim)';
        }
    }

    // ── Torque — ref 300 Nm (2KD-FTV) ──
    _t(OE['v-trqn'], Math.round(d.tq) + ' Nm');
    _t(OE['v-trqr'], d.tr + ' Nm');
    const tqp = d.tr > 0 ? Math.max(0, d.tq / d.tr * 100) : 0;
    _t(OE['v-trqp'], Math.round(tqp) + '%');
    _b(OE['b-trq'],  tqp);

    // ── Smoke Opacity (dp) — bukan DPF, 2KD-FTV tidak punya DPF ──
    _t(OE['v-dpf'], d.dp.toFixed(1) + '%');
    _b(OE['b-dpf'], d.dp);

    // ── Engine Runtime ──
    const rt = Math.floor(d.rt);
    if (rt !== _prevRtm) {
        _prevRtm = rt;
        const h = Math.floor(rt / 3600);
        const m = Math.floor((rt % 3600) / 60);
        const s = rt % 60;
        _t(OE['v-rtm2'],
            String(h).padStart(2,'0') + ':' +
            String(m).padStart(2,'0') + ':' +
            String(s).padStart(2,'0'));
    }
    _t(OE['v-trip'], d.tk.toFixed(1) + ' KM TRIP');

    // ── Dashboard Warning Lights ──
    _warn(OE.$wl.cel,  d.ml        ? 'b' : null);  // CEL / MIL
    _warn(OE.$wl.tmp,  d.c  > 100  ? 'o' : null);  // Coolant panas
    _warn(OE.$wl.atf,  d.o  > 115  ? 'o' : null);  // Oil panas
    _warn(OE.$wl.fuel, d.f  < 15   ? 'o' : null);  // BBM kritis
    _warn(OE.$wl.batt, d.bv < 11.5 ? 'r' : null);  // Aki lemah
    _warn(OE.$wl.egt,  d.eg > 650  ? 'o' : null);  // EGT tinggi
    _warn(OE.$wl.dpfw, d.dp > 60   ? 'o' : null);  // Smoke tinggi
    // Glow plug — tidak ada data OBD langsung, always off
    _warn(OE.$wl.glow, null);
}
