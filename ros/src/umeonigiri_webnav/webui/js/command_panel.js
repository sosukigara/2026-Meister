// SPDX-License-Identifier: MIT

import { getJson, postJson } from './api.js';
import { createCommandCard } from './command_card.js';
import { createDecisionInbox } from './decision_inbox.js';
import { createEmptyState } from './empty_state.js';
import { clearParseCache, parseCommand } from './nlu/nlu.js';
import { saveAlias } from './nlu/nlu_aliases.js';
import { createWorkingPill } from './working_pill.js';

const INTENT_LABELS = {
  move: '移動',
  stop: '停止',
  work: '作業',
  wait: '待機',
  navigate: '自律移動',
  sequence: '連続',
  unknown: '不明',
};

const STATE_META = {
  idle: { label: '待機', tone: 'idle' },
  running: { label: '実行中', tone: 'active' },
  succeeded: { label: '完了', tone: 'ok' },
  stopped: { label: '緊急停止', tone: 'warn' },
  canceled: { label: '停止', tone: 'warn' },
  failed: { label: '失敗', tone: 'bad' },
  unavailable: { label: '無効', tone: 'idle' },
};

const TIER_LABELS = {
  rule: 'ルール',
  semantic: '類似一致',
  alias: '学習済',
};

function summarizeStep(cmd) {
  if (!cmd || typeof cmd !== 'object') { return '—'; }
  if (cmd.action === 'emergency_stop') { return '緊急停止'; }
  if (cmd.action === 'grasp') { return '自動把持'; }
  if (cmd.action === 'release') { return 'グリッパー開放'; }
  if (cmd.action === 'place') { return '配置'; }
  if (cmd.action === 'wait') { return `待機 ${cmd.duration_s ?? 3}秒`; }
  if (cmd.action === 'goto_waypoint' || cmd.action === 'navigate') {
    return `${cmd.label || '指定地点'}へ移動 (${cmd.x ?? 0}, ${cmd.y ?? 0})`;
  }
  if (cmd.action === 'move') {
    const parts = [];
    if (cmd.angular_z_deg) {
      let dir = cmd.angular_z_deg > 0 ? '左旋回' : '右旋回';
      if (cmd.direction === 'turn_around') { dir = '反転'; }
      else if (cmd.direction?.startsWith('spin_')) { dir = '一回転'; }
      parts.push(`${dir} ${Math.abs(cmd.angular_z_deg)}°`);
      if (cmd.linear_x_m) {
        parts.push(`${cmd.linear_x_m > 0 ? '前進' : '後退'} ${Math.abs(cmd.linear_x_m)}m`);
      } else if (cmd.distance_m) {
        parts.push(`前進 ${cmd.distance_m}m`);
      }
    } else if (cmd.linear_y_m) {
      const dir = cmd.linear_y_m > 0 ? '左横移動' : '右横移動';
      parts.push(`${dir} ${Math.abs(cmd.linear_y_m)}m`);
    } else if (cmd.linear_x_m) {
      const dir = cmd.linear_x_m > 0 ? '前進' : '後退';
      parts.push(`${dir} ${Math.abs(cmd.linear_x_m)}m`);
    }
    if (cmd.speed === 'slow') { parts.push('(低速)'); }
    else if (cmd.speed === 'fast') { parts.push('(高速)'); }
    return parts.join(' + ') || '移動';
  }
  return cmd.action || '—';
}

export function summarizeParsed(parsed) {
  if (!parsed || parsed.intent === 'unknown') { return '指令として認識できません'; }
  if (parsed.intent === 'sequence' && Array.isArray(parsed.commands)) {
    return parsed.commands.map(summarizeStep).join(' → ');
  }
  return summarizeStep(parsed.command);
}

export function createCommandPanel({
  badgeEl,
  voiceBtn,
  voiceStatusEl,
  autoExecEl,
  formEl,
  inputEl,
  cancelEl,
  presetsEl,
  previewIntentEl,
  previewTierEl,
  previewSummaryEl,
  candidatesEl,
  previewJsonEl,
  getWaypoints,
  statusMsgEl,
  progressBarEl,
  workingPillEl,
  workingPillLabelEl,
  historyEl,
  onNotice,
  onState,
}) {
  const SpeechRec = window.SpeechRecognition || window.webkitSpeechRecognition || null;
  let recognition = null;
  let listening = false;
  let voiceStarting = false;
  let running = false;
  let pollBusy = false;
  let inFlightCount = 0;
  let stateSeq = 0;
  let lastState = 'idle';
  let lastExecuted = null;
  let history = [];
  const decisionPayloads = new Map();

  const workingPill = workingPillEl
    ? createWorkingPill({
        rootEl: workingPillEl,
        labelEl: workingPillLabelEl || null,
      })
    : null;

  function handleDecision(decision, choice) {
    const payload = decisionPayloads.get(decision?.id);
    if (choice !== 'primary' || !payload) { return; }
    const { rawText, cand, parsed } = payload;
    saveAlias(rawText, cand.canonical_text);
    clearParseCache();
    onNotice?.(`学習しました: 「${rawText}」→ ${summarizeStep(cand.command)}`, 'ok');
    executeParsed(rawText, {
      ...parsed,
      intent: cand.intent,
      command: cand.command,
      confidence: cand.score,
      needs_confirmation: false,
      nlu_tier: 'alias',
    }, 'text');
  }

  const inbox = candidatesEl
    ? createDecisionInbox({ containerEl: candidatesEl, onDecide: handleDecision })
    : null;

  function setVoiceStatus(text, tone = 'idle') {
    if (!voiceStatusEl) { return; }
    voiceStatusEl.textContent = text;
    voiceStatusEl.dataset.tone = tone;
  }

  function renderCandidates(rawText, parsed) {
    if (!candidatesEl || !inbox) { return; }
    decisionPayloads.clear();
    if (!parsed || !parsed.needs_confirmation || !Array.isArray(parsed.candidates) || parsed.candidates.length === 0) {
      inbox.show([]);
      return;
    }
    const decisions = parsed.candidates.map((cand, index) => {
      const id = `cand-${index}`;
      decisionPayloads.set(id, { rawText, cand, parsed });
      return {
        id,
        title: summarizeStep(cand.command),
        detail: `「${rawText}」 → ${cand.canonical_text}`,
        primary: '実行',
        secondary: '実行しない',
      };
    });
    inbox.show(decisions);
  }

  function renderPreview(text) {
    const trimmed = (text || '').trim();
    if (!trimmed) {
      previewIntentEl.textContent = '待機';
      previewIntentEl.dataset.tone = 'idle';
      previewTierEl.textContent = 'Linear+TF-IDF';
      previewSummaryEl.textContent = '音声またはテキストで指示を入力してください';
      previewJsonEl.textContent = '{}';
      renderCandidates('', null);
      return null;
    }
    const parsed = parseCommand(trimmed, {
      waypoints: getWaypoints?.() || [],
      lastCommand: lastExecuted,
    });
    const intentLabel = Object.hasOwn(INTENT_LABELS, parsed.intent)
      ? INTENT_LABELS[parsed.intent]
      : parsed.intent;
    const confPct = Math.round((parsed.confidence || 0) * 100);
    if (parsed.intent === 'unknown') {
      previewIntentEl.textContent = parsed.needs_confirmation ? '要確認' : '不明';
    } else {
      previewIntentEl.textContent = `${intentLabel} (${confPct}%)`;
    }
    let previewTone = 'ok';
    if (parsed.intent === 'stop') { previewTone = 'bad'; }
    else if (parsed.intent === 'unknown') { previewTone = 'warn'; }
    previewIntentEl.dataset.tone = previewTone;
    previewTierEl.textContent = Object.hasOwn(TIER_LABELS, parsed.nlu_tier)
      ? TIER_LABELS[parsed.nlu_tier]
      : (parsed.nlu_tier || 'Rule');
    previewSummaryEl.textContent = parsed.needs_confirmation
      ? '候補からタップして実行（次回から自動記憶）'
      : summarizeParsed(parsed);
    previewJsonEl.textContent = JSON.stringify(parsed, null, 2);
    renderCandidates(trimmed, parsed);
    return parsed;
  }

  function pushHistory(text, parsed, statusText, tone) {
    const now = new Date();
    const hh = String(now.getHours()).padStart(2, '0');
    const mm = String(now.getMinutes()).padStart(2, '0');
    const ss = String(now.getSeconds()).padStart(2, '0');
    history.unshift({
      time: `${hh}:${mm}:${ss}`,
      text,
      summary: summarizeParsed(parsed),
      tier: Object.hasOwn(TIER_LABELS, parsed.nlu_tier) ? TIER_LABELS[parsed.nlu_tier] : (parsed.nlu_tier || 'Rule'),
      statusText,
      tone,
      parsed,
    });
    if (history.length > 20) { history = history.slice(0, 20); }
    renderHistory();
  }

  function renderHistory() {
    if (!historyEl) { return; }
    historyEl.replaceChildren();
    if (history.length === 0) {
      const li = document.createElement('li');
      li.className = 'cmd-history-empty';
      li.append(createEmptyState({ title: '実行履歴はありません', icon: 'cmd', bare: true }));
      historyEl.appendChild(li);
      return;
    }
    for (let index = 0; index < history.length; index += 1) {
      const item = history[index];
      historyEl.appendChild(createCommandCard({
        item,
        idPrefix: `cmd-hist-${index}`,
        openOnError: true,
        onRetry: (entry) => executeParsed(entry.text, entry.parsed, 'text'),
      }));
    }
  }

  async function executeParsed(text, parsed, source = 'text') {
    if (inFlightCount > 0 && parsed.intent !== 'stop') { return; }
    inFlightCount += 1;
    const seq = ++stateSeq;
    try {
      const resp = await postJson('/api/command', parsed);
      if (parsed.intent !== 'stop') {
        lastExecuted = parsed;
      }
      renderCandidates('', null);
      const summary = summarizeParsed(parsed);
      const prefix = source === 'voice' ? '音声指令' : 'テキスト指令';
      onNotice?.(`${prefix}: ${summary}`, parsed.intent === 'stop' ? 'warn' : 'ok');
      pushHistory(text, parsed, parsed.intent === 'stop' ? '停止' : '送信', parsed.intent === 'stop' ? 'warn' : 'ok');
      if (seq === stateSeq && resp && resp.command) {
        applyStatus(resp.command);
      }
    } catch (error) {
      onNotice?.(`指令を実行できません: ${error.message}`, 'error');
      pushHistory(text, parsed, 'エラー', 'bad');
    } finally {
      inFlightCount = Math.max(0, inFlightCount - 1);
    }
  }

  async function executeText(rawText, source = 'text') {
    const text = (rawText || '').trim();
    if (!text) { return; }
    const parsed = renderPreview(text);
    if (!parsed || parsed.intent === 'unknown') {
      let reason = 'ロボット指令として解釈できませんでした';
      if (parsed?.reason === 'negated_command') { reason = '否定表現のため実行しませんでした'; }
      else if (parsed?.reason === 'missing_waypoint') { reason = `目的地 ${parsed.missing_waypoint} が登録されていません`; }
      else if (parsed?.reason === 'no_previous_command') { reason = '直前の指令履歴がありません'; }
      else if (parsed?.needs_confirmation) { reason = '候補チップから意図を選択してください'; }
      onNotice?.(`指令: ${reason}（「${text}」）`, 'warn');
      pushHistory(text, parsed || { intent: 'unknown' }, parsed?.needs_confirmation ? '要確認' : '未実行', 'warn');
      return;
    }
    await executeParsed(text, parsed, source);
  }

  async function cancelCommand() {
    const seq = ++stateSeq;
    try {
      const resp = await postJson('/api/command/cancel');
      onNotice?.('音声/テキスト指令を停止しました', 'warn');
      if (seq === stateSeq && resp && resp.command) { applyStatus(resp.command); }
    } catch (error) {
      onNotice?.(`指令を停止できません: ${error.message}`, 'error');
    }
  }

  function applyStatus(st) {
    if (!st || typeof st !== 'object') { return; }
    const state = st.state || 'idle';
    const meta = Object.hasOwn(STATE_META, state) ? STATE_META[state] : STATE_META.idle;
    running = state === 'running';

    if (badgeEl) {
      badgeEl.textContent = meta.label;
      badgeEl.dataset.tone = meta.tone;
    }
    if (statusMsgEl) {
      const stepInfo = st.step_count > 1 && running
        ? ` [${(st.step_index || 0) + 1}/${st.step_count}]`
        : '';
      const rawMsg = typeof st.message === 'string' ? st.message.trim() : '';
      const showMsg = Boolean(rawMsg && (state !== 'idle' || rawMsg !== '待機中'));
      statusMsgEl.hidden = !showMsg && !stepInfo;
      statusMsgEl.textContent = showMsg || stepInfo ? `${rawMsg}${stepInfo}` : '';
    }
    if (workingPill) {
      const stepInfo = st.step_count > 1 && running
        ? ` [${(st.step_index || 0) + 1}/${st.step_count}]`
        : '';
      const statusLabel = (st.message || '待機中') + stepInfo;
      if (running) {
        if (workingPill.isActive()) { workingPill.setPhase(statusLabel); }
        else { workingPill.start(statusLabel); }
      } else if (state === 'succeeded') {
        workingPill.finish('完了');
      } else if (state === 'failed') {
        workingPill.finish('失敗');
      } else if (state === 'stopped' || state === 'canceled') {
        workingPill.finish(meta.label);
      } else if (state === 'idle' || state === 'unavailable') {
        workingPill.reset();
      } else {
        workingPill.reset();
      }
    }
    if (progressBarEl) {
      let pct = 0;
      if (running) { pct = Math.max(4, Math.min(100, Math.round((st.progress || 0) * 100))); }
      else if (state === 'succeeded') { pct = 100; }
      progressBarEl.style.width = `${pct}%`;
    }
    if (cancelEl) {
      cancelEl.disabled = !running;
    }
    if (state !== lastState) {
      if (lastState === 'running' && state === 'succeeded') {
        onNotice?.(`指令完了: ${st.raw_text || st.message}`, 'ok');
      } else if (lastState === 'running' && state === 'failed') {
        onNotice?.(`指令失敗: ${st.message}`, 'error');
      }
      lastState = state;
    }
    onState?.({ running, state, label: meta.label, tone: meta.tone, message: st.message || '' });
  }

  async function poll() {
    if (pollBusy) { return; }
    pollBusy = true;
    const seq = stateSeq;
    try {
      const st = await getJson('/api/command/status');
      if (seq === stateSeq) { applyStatus(st); }
    } catch {
      // Offline banner is handled globally by api.js.
    } finally {
      pollBusy = false;
    }
  }

  function stopVoice() {
    if (!listening && !voiceStarting) { return; }
    listening = false;
    voiceStarting = false;
    voiceBtn?.classList.remove('is-listening');
    voiceBtn?.setAttribute('aria-pressed', 'false');
    if (voiceBtn) { voiceBtn.textContent = '音声入力'; }
    try {
      recognition?.stop();
    } catch {
    }
  }

  function startVoice() {
    if (!SpeechRec) {
      onNotice?.('このブラウザは音声認識 API に未対応です。テキスト入力をご利用ください', 'warn');
      return;
    }
    if (listening || voiceStarting) {
      stopVoice();
      return;
    }
    if (!recognition) {
      recognition = new SpeechRec();
      recognition.lang = 'ja-JP';
      recognition.interimResults = true;
      recognition.continuous = false;
      recognition.maxAlternatives = 1;

      recognition.onstart = () => {
        voiceStarting = false;
        listening = true;
        voiceBtn?.classList.add('is-listening');
        voiceBtn?.setAttribute('aria-pressed', 'true');
        if (voiceBtn) { voiceBtn.textContent = '聞き取り停止'; }
        setVoiceStatus('聞き取り中...', 'active');
      };

      recognition.onresult = (event) => {
        let interim = '';
        let finalText = '';
        for (let i = event.resultIndex; i < event.results.length; i += 1) {
          const transcript = event.results[i][0]?.transcript || '';
          if (event.results[i].isFinal) {
            finalText += transcript;
          } else {
            interim += transcript;
          }
        }
        const shown = (finalText || interim).trim();
        if (shown && inputEl) {
          inputEl.value = shown;
          renderPreview(shown);
        }
        if (finalText.trim()) {
          setVoiceStatus(`認識: ${finalText.trim()}`, 'ok');
          if (!autoExecEl || autoExecEl.checked) {
            executeText(finalText.trim(), 'voice');
          }
        }
      };

      recognition.onerror = (event) => {
        voiceStarting = false;
        listening = false;
        voiceBtn?.classList.remove('is-listening');
        voiceBtn?.setAttribute('aria-pressed', 'false');
        if (voiceBtn) { voiceBtn.textContent = '音声入力'; }
        let msg = `音声認識エラー (${event.error})`;
        if (event.error === 'not-allowed') { msg = 'マイク権限が拒否されました'; }
        else if (event.error === 'no-speech') { msg = '音声が検出されませんでした'; }
        setVoiceStatus(msg, 'warn');
        if (event.error !== 'no-speech' && event.error !== 'aborted') {
          onNotice?.(msg, 'warn');
        }
      };

      recognition.onend = () => {
        voiceStarting = false;
        listening = false;
        voiceBtn?.classList.remove('is-listening');
        voiceBtn?.setAttribute('aria-pressed', 'false');
        if (voiceBtn) { voiceBtn.textContent = '音声入力'; }
        if (voiceStatusEl && voiceStatusEl.dataset.tone === 'active') {
          setVoiceStatus('音声待機 (ja-JP)', 'idle');
        }
      };
    }

    voiceStarting = true;
    try {
      recognition.start();
    } catch (error) {
      voiceStarting = false;
      setVoiceStatus(`開始失敗: ${error.message}`, 'bad');
    }
  }

  document.addEventListener('visibilitychange', () => {
    if (document.hidden && (listening || voiceStarting)) {
      stopVoice();
    }
  });

  if (SpeechRec) {
    setVoiceStatus('音声待機 (ja-JP)', 'idle');
    voiceBtn?.addEventListener('click', startVoice);
  } else {
    setVoiceStatus('音声未対応（テキスト可）', 'idle');
    if (voiceBtn) {
      voiceBtn.disabled = true;
      voiceBtn.title = 'このブラウザでは Web Speech API が利用できません';
    }
  }

  inputEl?.addEventListener('input', () => {
    renderPreview(inputEl.value);
  });

  formEl?.addEventListener('submit', (event) => {
    event.preventDefault();
    executeText(inputEl?.value || '', 'text');
  });

  cancelEl?.addEventListener('click', cancelCommand);

  presetsEl?.addEventListener('click', (event) => {
    const btn = event.target.closest('button[data-cmd]');
    if (!btn) { return; }
    const text = btn.dataset.cmd || '';
    if (inputEl) { inputEl.value = text; }
    executeText(text, 'text');
  });

  renderPreview('');
  renderHistory();

  return {
    poll,
    cancel: cancelCommand,
    isRunning: () => running,
    focusInput: () => inputEl?.focus(),
    toggleVoice: startVoice,
  };
}
