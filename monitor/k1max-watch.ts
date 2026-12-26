#!/usr/bin/env bun
// Local-only K1 Max print monitor, snapshotter & CV defect guard (zero cloud).
// Polls Moonraker at ${K1MAX_HOST}:7125 every 30s via launchd; saves 720p snapshots to
// ~/assistant/inbox/printer/ and sends macOS notifications on:
//   - Layer 1 complete (z_pos >= 0.42 or current_layer >= 2)
//   - Persistent visual print defects (spaghetti chaos, scorched PETG booger, bed detachment)
//   - Print complete, paused, or error

import { copyFile, mkdir, readFile, writeFile } from 'node:fs/promises';
import { homedir } from 'node:os';
import { join } from 'node:path';

const HOST = process.env.K1MAX_HOST || 'k1max.local';
const MOONRAKER = `http://${HOST}:7125`;
const SNAPSHOT_URL = `http://${HOST}:4409/webcam/?action=snapshot`;
const OUT_DIR = process.env.K1MAX_WATCH_DIR || join(homedir(), '.local', 'share', 'k1max-watch');
const STATE_FILE = join(OUT_DIR, 'state.json');
const LIVE_SNAP = join(OUT_DIR, 'latest_live.jpg');
const BASELINE_SNAP = join(OUT_DIR, 'baseline_current.jpg');
const DEFAULT_EMPTY_SNAP = join(OUT_DIR, 'baseline_empty_ref.jpg');

const PYTHON_BIN = process.env.PYTHON_BIN || 'python3';
const CV_SCRIPT = join(import.meta.dir, 'k1max_cv_check.py');
const DEFECT_COOLDOWN_MS = 15 * 60 * 1000; // 15 min cooldown between defect alerts

interface WatchState {
    filename: string;
    lastState: string;
    layer1Notified: boolean;
    hasBaseline?: boolean;
    refPlatePx?: number;
    defectStrikes?: number;
    lastDefectAlertAt?: number;
}

interface CvResult {
    ok: boolean;
    DefectSuspect: boolean;
    reasons: string[];
    metrics?: {
        fg_px: number;
        plate_px: number;
        clustered_booger_px: number;
        ridge_px: number;
        chaotic_tiles: number;
    };
}

async function notify(title: string, subtitle: string, body: string): Promise<void> {
    const clean = (s: string) => s.replace(/[\x00-\x1F\x7F]+/g, ' ').trim();
    const proc = Bun.spawn(
        [
            'osascript',
            '-e', 'on run {t, s, b}',
            '-e', 'display notification b with title t subtitle s',
            '-e', 'end run',
            '--',
            clean(title),
            clean(subtitle),
            clean(body),
        ],
        { stdout: 'ignore', stderr: 'ignore' },
    );
    await proc.exited;
}

async function fetchSnapshotTo(destPath: string): Promise<boolean> {
    try {
        const res = await fetch(SNAPSHOT_URL, { signal: AbortSignal.timeout(4000) });
        if (!res.ok) return false;
        const buf = Buffer.from(await res.arrayBuffer());
        if (buf.length < 1000) return false;
        await writeFile(destPath, buf);
        return true;
    } catch {
        return false;
    }
}

async function saveArchiveSnapshot(tag: string, fromPath?: string): Promise<string | null> {
    const ts = new Date().toISOString().replace(/[:.]/g, '-');
    const outPath = join(OUT_DIR, `${ts}_${tag}.jpg`);
    if (fromPath) {
        try {
            await copyFile(fromPath, outPath);
            return outPath;
        } catch {}
    }
    return (await fetchSnapshotTo(outPath)) ? outPath : null;
}

async function runCvCheck(
    currentPath: string,
    hasBaseline: boolean,
    refPlatePx: number,
    zPos: number,
): Promise<CvResult | null> {
    try {
        const args = [
            PYTHON_BIN,
            CV_SCRIPT,
            '--current', currentPath,
            '--prev-plate-px', String(Math.round(refPlatePx)),
            '--z-pos', zPos.toFixed(2),
        ];
        if (hasBaseline) {
            args.push('--baseline', BASELINE_SNAP);
        } else {
            args.push('--baseline', DEFAULT_EMPTY_SNAP);
        }
        const proc = Bun.spawn(args, { stdout: 'pipe', stderr: 'ignore' });
        const txt = await new Response(proc.stdout).text();
        await proc.exited;
        return JSON.parse(txt.trim()) as CvResult;
    } catch {
        return null;
    }
}

async function main() {
    await mkdir(OUT_DIR, { recursive: true });

    let prev: WatchState = {
        filename: '',
        lastState: '',
        layer1Notified: false,
        hasBaseline: false,
        refPlatePx: 0,
        defectStrikes: 0,
        lastDefectAlertAt: 0,
    };
    try {
        prev = { ...prev, ...JSON.parse(await readFile(STATE_FILE, 'utf8')) };
    } catch {}

    let status: any;
    try {
        const res = await fetch(
            `${MOONRAKER}/printer/objects/query?print_stats&heater_bed&extruder`,
            { signal: AbortSignal.timeout(3000) },
        );
        if (!res.ok) return;
        const data = (await res.json()) as any;
        status = data?.result?.status;
    } catch {
        // Printer offline or sleeping - stay silent
        return;
    }

    const ps = status?.print_stats;
    if (!ps) return;

    const state = String(ps.state || '');
    const filename = String(ps.filename || '');
    const zPos = Number(ps.z_pos || 0);
    const curLayer = Number(ps.info?.current_layer || 0);

    // New print started -> reset per-print tracking
    if (state === 'printing' && (filename !== prev.filename || prev.lastState !== 'printing')) {
        prev = {
            filename,
            lastState: 'printing',
            layer1Notified: false,
            hasBaseline: false,
            refPlatePx: 0,
            defectStrikes: 0,
            lastDefectAlertAt: 0,
        };
    }

    // Capture empty-plate baseline during START_PRINT soak/homing before extrusion begins
    if (state === 'printing' && !prev.hasBaseline && curLayer === 0 && zPos < 0.22) {
        if (await fetchSnapshotTo(BASELINE_SNAP)) {
            prev.hasBaseline = true;
        }
    }

    // Layer 1 completion snapshot
    if (state === 'printing' && !prev.layer1Notified && (curLayer >= 2 || zPos >= 0.42)) {
        const gotLive = await fetchSnapshotTo(LIVE_SNAP);
        const snap = await saveArchiveSnapshot('layer1', gotLive ? LIVE_SNAP : undefined);
        prev.layer1Notified = true;
        await notify(
            'K1 Max: Layer 1 complete',
            filename || 'Active print',
            snap ? `Snapshot saved: ${snap.split('/').pop()}` : 'Check Mainsail camera',
        );
    }

    // Active local CV defect guard (Layers 2+, 2-strike 60s persistence to avoid toolhead false positives)
    if (state === 'printing' && (curLayer >= 2 || zPos >= 0.45)) {
        if (await fetchSnapshotTo(LIVE_SNAP)) {
            const cv = await runCvCheck(
                LIVE_SNAP,
                Boolean(prev.hasBaseline),
                Number(prev.refPlatePx || 0),
                zPos,
            );
            if (cv) {
                const curPlatePx = Number(cv.metrics?.plate_px || 0);
                if (cv.DefectSuspect) {
                    prev.defectStrikes = Number(prev.defectStrikes || 0) + 1;
                    const now = Date.now();
                    if (
                        prev.defectStrikes >= 2 &&
                        now - Number(prev.lastDefectAlertAt || 0) >= DEFECT_COOLDOWN_MS
                    ) {
                        const snap = await saveArchiveSnapshot('defect_suspect', LIVE_SNAP);
                        prev.lastDefectAlertAt = now;
                        const reasonText = cv.reasons.join(', ');
                        await notify(
                            'K1 Max: Visual Defect Detected',
                            filename || 'Check active print',
                            `${reasonText}${snap ? ` (${snap.split('/').pop()})` : ''}`,
                        );
                    }
                } else {
                    prev.defectStrikes = 0;
                    if (curPlatePx > 0) {
                        prev.refPlatePx =
                            Number(prev.refPlatePx || 0) > 0
                                ? Math.round(0.85 * Number(prev.refPlatePx) + 0.15 * curPlatePx)
                                : curPlatePx;
                    }
                }
            }
        }
    }

    // Terminal / attention transitions
    if (state !== prev.lastState && (state === 'complete' || state === 'error' || state === 'paused')) {
        const snap = await saveArchiveSnapshot(state);
        await notify(
            `K1 Max: Print ${state}`,
            filename || 'K1 Max',
            snap ? `Snapshot saved: ${snap.split('/').pop()}` : (ps.message || state),
        );
    }

    prev.lastState = state;
    prev.filename = filename;
    await writeFile(STATE_FILE, JSON.stringify(prev, null, 2) + '\n', 'utf8');
}

main().catch(() => {});
