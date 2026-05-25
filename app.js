/* ================================================================
   APP.JS  v2.0
   Toyota Fortuner AutoSys — Core App Logic
   BLE connection, slide swipe, render scheduler,
   reconnect otomatis, toast, emergency commands
   ================================================================ */

"use strict";

// ── BLE UUIDs ──
const SERVICE_UUID  = "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
const OBD_CHAR_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a8";
const SYS_CHAR_UUID = "dead0001-dead-dead-dead-deaddeadc0de";
const CMD_CHAR_UUID = "dead0002-dead-dead-dead-deaddeadc0de";

// ── BLE State ──
let bleDevice, bleServer, cmdCharacteristic;
let isBleConnected = false;

// ── Slide State ──
let currentSlide = 0;
let touchStartX  = 0;

// ── DOM ──
const slider       = document.getElementById('slider');
const appContainer = document.getElementById('app-container');

// Cache elemen yang dipakai bersama
const SHARED = {};
['toast','start-overlay','app-wrapper',
 'hdr-conn-txt','header-content','footer-content'
].forEach(id => { SHARED[id] = document.getElementById(id); });

// ── Render Scheduler (RAF batch) ──
const decoder   = new TextDecoder();
const _enc      = new TextEncoder();
let _pendingOBD = null;
let _pendingSYS = null;
let _rafId      = 0;

function _scheduleRender() {
    if (_rafId) return;
    _rafId = requestAnimationFrame(() => {
        _rafId = 0;
        if (_pendingOBD) { renderOBD(_pendingOBD); _pendingOBD = null; }
        if (_pendingSYS) { renderSYS(_pendingSYS); _pendingSYS = null; }
    });
}

// ── BLE Data Handlers ──
function handleOBDData(e) {
    try { _pendingOBD = JSON.parse(decoder.decode(e.target.value)); _scheduleRender(); }
    catch (x) { console.error('OBD parse:', x); }
}
function handleSysData(e) {
    try { _pendingSYS = JSON.parse(decoder.decode(e.target.value)); _scheduleRender(); }
    catch (x) { console.error('SYS parse:', x); }
}

// ── Toast ──
function toast(msg, type) {
    const t = SHARED['toast'];
    t.textContent = msg;
    t.className   = 'show ' + type;
    setTimeout(() => { t.className = type; }, 3000);
}

// ── Send BLE Command ──
async function sendCommand(cmd) {
    if (!isBleConnected || !cmdCharacteristic) {
        toast("BLE tidak terhubung", "err"); return;
    }
    try {
        const enc = _enc.encode(cmd);
        if (cmdCharacteristic.properties.writeWithoutResponse)
            await cmdCharacteristic.writeValueWithoutResponse(enc);
        else
            await cmdCharacteristic.writeValue(enc);
        console.log("CMD:", cmd);
    } catch (e) {
        console.error("BLE write:", e);
        toast("Gagal kirim: " + cmd, "err");
    }
}

// ── Connect BLE ──
async function connectBLE() {
    try {
        toast("Mencari Fortuner AutoSys...", "inf");
        bleDevice = await navigator.bluetooth.requestDevice({
            filters: [{ name: "Fortuner_AutoSys_v1" }],
            optionalServices: [SERVICE_UUID]
        });
        bleDevice.addEventListener('gattserverdisconnected', onDisconnected);
        bleServer = await bleDevice.gatt.connect();
        const svc = await bleServer.getPrimaryService(SERVICE_UUID);

        const oc = await svc.getCharacteristic(OBD_CHAR_UUID);
        await oc.startNotifications();
        oc.addEventListener('characteristicvaluechanged', handleOBDData);

        const sc = await svc.getCharacteristic(SYS_CHAR_UUID);
        await sc.startNotifications();
        sc.addEventListener('characteristicvaluechanged', handleSysData);

        cmdCharacteristic = await svc.getCharacteristic(CMD_CHAR_UUID);

        isBleConnected = true;
        SHARED['start-overlay'].classList.add('hidden');
        SHARED['app-wrapper'].style.display = 'flex';
        SHARED['hdr-conn-txt'].textContent  = "CONNECTED — WAITING DATA...";
        toast("T Fortuner Terhubung!", "ok");

        // Setelah 3 detik ganti header ke footer bar
        setTimeout(() => {
            SHARED['header-content'].style.opacity = '0';
            setTimeout(() => { SHARED['footer-content'].style.opacity = '1'; }, 500);
        }, 3000);

        // Tampilkan AC footer setelah 3.5 detik
        setTimeout(() => showACFooter(), 3500);

    } catch (e) {
        console.error(e);
        toast("Koneksi gagal / dibatalkan", "err");
    }
}

// ── Disconnect Handler ──
function onDisconnected() {
    isBleConnected    = false;
    cmdCharacteristic = null;
    hideACFooter();
    SHARED['hdr-conn-txt'].textContent = "TERPUTUS — reconnecting...";
    SHARED['hdr-conn-txt'].style.color = "#f85149";
    toast("Bluetooth Terputus!", "err");
    _tryReconnect();
}

// ── Auto Reconnect (maks 5x, exponential backoff) ──
let _reconCount = 0;
const MAX_RECON = 5;

function _tryReconnect() {
    if (_reconCount >= MAX_RECON) {
        toast("Gagal reconnect. Silakan refresh.", "err");
        SHARED['hdr-conn-txt'].textContent = "RECONNECT GAGAL — Refresh";
        return;
    }
    _reconCount++;
    const delay = Math.min(1000 * _reconCount, 5000);
    SHARED['hdr-conn-txt'].textContent = `Reconnect ke-${_reconCount}/${MAX_RECON}...`;

    setTimeout(async () => {
        try {
            if (!bleDevice) { location.reload(); return; }
            bleServer = await bleDevice.gatt.connect();
            const svc = await bleServer.getPrimaryService(SERVICE_UUID);
            const oc  = await svc.getCharacteristic(OBD_CHAR_UUID);
            await oc.startNotifications();
            oc.addEventListener('characteristicvaluechanged', handleOBDData);
            const sc  = await svc.getCharacteristic(SYS_CHAR_UUID);
            await sc.startNotifications();
            sc.addEventListener('characteristicvaluechanged', handleSysData);
            cmdCharacteristic = await svc.getCharacteristic(CMD_CHAR_UUID);
            isBleConnected = true;
            _reconCount    = 0;
            SHARED['hdr-conn-txt'].style.color   = "#EB0A1E";
            SHARED['hdr-conn-txt'].textContent   = "RECONNECTED ✓";
            toast("Reconnect berhasil!", "ok");
            setTimeout(() => showACFooter(), 1000);
        } catch (e) {
            console.warn("Reconnect", _reconCount, "gagal:", e);
            _tryReconnect();
        }
    }, delay);
}

// ── Slide Swipe ──
appContainer.addEventListener('touchstart', e => {
    touchStartX = e.changedTouches[0].screenX;
}, { passive: true });

appContainer.addEventListener('touchend', e => {
    if (!isBleConnected) return;
    const delta = touchStartX - e.changedTouches[0].screenX;
    if (Math.abs(delta) < 50) return;
    currentSlide = delta > 0 ? 1 : 0;
    slider.style.transform = currentSlide ? 'translateX(-100vw)' : 'translateX(0)';
}, { passive: true });

// ── Emergency Commands ──
function doEmergency() { sendCommand('EMRG'); }
function doReset()     { sendCommand('RESET'); }
function doCal()       { sendCommand('CAL17'); }
