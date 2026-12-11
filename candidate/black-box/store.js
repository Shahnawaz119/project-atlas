/**
 * PROJECT ATLAS — Engineering Black Box store (Level 2, implemented)
 *
 * Persistent shift handover for ATLAS-6R. Data lives in
 * `candidate/black-box/handover.json` (structured facts: verified vs
 * outdated/false claims, with citations) and `handover.md` (human-readable
 * twin). Extra entries appended via saveEntry() persist to
 * `candidate/black-box/entries.json` across process restarts.
 *
 * A brand-new engineer / AI chat can call exportHandover() and immediately
 * know what is true, what is debunked, what changed, and what to do next —
 * without re-reading the raw shift logs.
 */

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const DIR = path.dirname(fileURLToPath(import.meta.url));
const HANDOVER_FILE = path.join(DIR, 'handover.json');
const ENTRIES_FILE = path.join(DIR, 'entries.json');

export const BLACK_BOX_STATUS = {
  implemented: true,
  message: 'Level 2 Black Box handover is implemented (handover.json + handover.md + this store).',
};

function readJson(file, fallback) {
  try {
    return JSON.parse(fs.readFileSync(file, 'utf8'));
  } catch {
    return fallback;
  }
}

function loadHandover() {
  return readJson(HANDOVER_FILE, {
    verified_facts: [],
    outdated_or_false_claims: [],
    what_changed: [],
    next_actions: [],
  });
}

function loadExtraEntries() {
  return readJson(ENTRIES_FILE, []);
}

function allEntries() {
  const h = loadHandover();
  const entries = [];
  for (const f of h.verified_facts || []) {
    entries.push({ id: f.id, kind: 'verified', claim: f.claim, citation: f.citation, source_record: f.source_record });
  }
  for (const c of h.outdated_or_false_claims || []) {
    entries.push({ id: c.id, kind: 'outdated_or_false', status: c.status, claim: c.claim, why: c.why, citation: c.citation, source_record: c.source_record });
  }
  for (const a of h.next_actions || []) {
    entries.push({ kind: 'next_action', claim: a });
  }
  for (const e of loadExtraEntries()) entries.push(e);
  return entries;
}

/**
 * Save a contextual engineering record (persisted to entries.json).
 * @param {object} entry - e.g. { kind: 'verified'|'outdated_or_false'|'note', claim, citation }
 */
export async function saveEntry(entry) {
  if (!entry || typeof entry !== 'object' || !entry.claim) {
    return { ok: false, message: 'saveEntry requires an object with a claim.' };
  }
  const extra = loadExtraEntries();
  const saved = { ...entry, savedAt: new Date().toISOString() };
  extra.push(saved);
  try {
    fs.writeFileSync(ENTRIES_FILE, JSON.stringify(extra, null, 2), 'utf8');
  } catch (err) {
    return { ok: false, message: `Could not persist entry: ${err.message}` };
  }
  return { ok: true, entry: saved, totalEntries: allEntries().length };
}

/** List all stored engineering context entries. */
export async function listEntries() {
  const entries = allEntries();
  return { ok: true, implemented: true, entries, count: entries.length };
}

/**
 * Query relevant context entries for a problem, file, or scenario.
 * @param {object} query - e.g. { text: 'speed', kind: 'verified' }
 */
export async function queryEntries(query = {}) {
  const entries = allEntries();
  const text = typeof query.text === 'string' ? query.text.toLowerCase() : '';
  const kind = typeof query.kind === 'string' ? query.kind.toLowerCase() : '';
  const hits = entries.filter((e) => {
    if (kind && String(e.kind || '').toLowerCase() !== kind) return false;
    if (!text) return true;
    const hay = JSON.stringify(e).toLowerCase();
    return text.split(/\s+/).every((w) => hay.includes(w));
  });
  return { ok: true, implemented: true, entries: hits, count: hits.length };
}

/** Generate a concise shift-handover summary for a fresh session. */
export async function exportHandover() {
  const h = loadHandover();
  const verified = h.verified_facts || [];
  const outdated = h.outdated_or_false_claims || [];
  const summary = {
    title: h.title || 'ATLAS-6R Shift Handover Black Box',
    version: h.version || 1,
    generated: h.generated || null,
    verifiedFacts: verified.map((f) => ({ id: f.id, claim: f.claim, citation: f.citation })),
    outdatedOrFalseClaims: outdated.map((c) => ({ id: c.id, status: c.status, claim: c.claim, why: c.why, citation: c.citation })),
    whatChanged: h.what_changed || [],
    codeFilesThatMatter: h.code_files_that_matter || [],
    nextActions: h.next_actions || [],
    openQuestions: h.open_questions || [],
    counts: { verified: verified.length, outdatedOrFalse: outdated.length },
    warning:
      'Do NOT trust: z=0.36 m barrier clearance (barrier is now 0.42 m, MC-412); speedScale max 0.80 (real max is 1.0, REC-02 was wrong); blaming IK for the gripper slip (it was GRIPPER_SLIP_FAULT, REC-06).',
  };
  return { ok: true, implemented: true, summary };
}
