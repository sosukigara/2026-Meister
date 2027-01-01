// SPDX-License-Identifier: MIT

const LETTER_SHORTCUTS = [
  ['f', 'fit'],
  ['t', 'toggleFollow'],
  ['g', 'toggleGrid'],
  ['z', 'undo'],
  ['v', 'toggleVision'],
  ['d', 'toggleVisionDebug'],
  ['r', 'toggleRosbag'],
  ['p', 'openParams'],
  ['y', 'toggleTheme'],
  ['1', 'tabRoute'],
  ['2', 'tabTeleop'],
  ['3', 'tabArm'],
  ['4', 'tabCmd'],
  ['5', 'tabLog'],
  ['+', 'zoomIn'],
  ['=', 'zoomIn'],
  ['-', 'zoomOut'],
  ['?', 'openHelp'],
];

const SHIFT_SHORTCUTS = [
  ['s', 'startCoverage'],
  ['c', 'clear'],
];

export function createShortcuts({ actions, sendButton, cancelButton, isTeleopKeyBlocked }) {
  window.addEventListener('keydown', (event) => {
    if (event.metaKey || event.ctrlKey || event.altKey) { return; }
    if (event.isComposing) { return; }
    const target = event.target instanceof Element ? event.target : null;
    if (!target) { return; }

    // Escape triggers emergency cancel when no modal dialog is open.
    if (event.key === 'Escape') {
      if (document.querySelector('dialog[open]')) { return; }
      if (!cancelButton.disabled) {
        actions.cancel();
        event.preventDefault();
      }
      return;
    }

    if (document.querySelector('dialog[open]')) { return; }
    if (target.closest('input, textarea, select, [contenteditable="true"]')) { return; }

    // Let focused buttons/links handle Enter/Space.
    if (
      (event.key === 'Enter' || event.key === ' ') &&
      target.closest('button, a, [role="button"], [role="switch"]')
    ) {
      return;
    }
    if (event.repeat) { return; }

    if (event.key === 'Enter') {
      if (!sendButton.disabled) {
        actions.send();
        event.preventDefault();
      }
      return;
    }

    const lowerKey = event.key.toLowerCase();
    if (typeof isTeleopKeyBlocked === 'function' && isTeleopKeyBlocked(lowerKey)) { return; }
    const table = event.shiftKey ? SHIFT_SHORTCUTS : LETTER_SHORTCUTS;
    const found = table.find(([key]) => key === lowerKey);
    if (!found && event.shiftKey) {
      // Allow Shift-produced symbols such as '?' or '+'.
      const sym = LETTER_SHORTCUTS.find(([key]) => key === event.key);
      if (sym && typeof actions[sym[1]] === 'function') {
        actions[sym[1]]();
        event.preventDefault();
      }
      return;
    }
    if (!found) { return; }
    const action = actions[found[1]];
    if (typeof action !== 'function') { return; }
    action();
    event.preventDefault();
  });
}
