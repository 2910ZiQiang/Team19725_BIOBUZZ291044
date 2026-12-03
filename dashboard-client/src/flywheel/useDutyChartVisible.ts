import { useCallback, useEffect, useState } from 'react';

const STORAGE_KEY = 'flywheelDutyChart';

let visible = true;
const listeners = new Set<() => void>();

function readStored(): boolean {
  try {
    const raw = window.localStorage.getItem(STORAGE_KEY);
    return raw === null ? true : raw === '1';
  } catch {
    return true;
  }
}

if (typeof window !== 'undefined') {
  visible = readStored();
}

function emit(): void {
  for (const listener of listeners) {
    listener();
  }
}

/**
 * Visibility of the "duty zoom" section below the event cards. Kept in a tiny
 * module store (not redux) because only the two flywheel sections read it, and
 * persisted so a page refresh keeps the user's choice.
 */
export function useDutyChartVisible(): [boolean, (next: boolean) => void] {
  const [value, setValue] = useState(visible);

  useEffect(() => {
    const listener = () => setValue(visible);
    listeners.add(listener);
    return () => {
      listeners.delete(listener);
    };
  }, []);

  const toggle = useCallback((next: boolean) => {
    visible = next;
    try {
      window.localStorage.setItem(STORAGE_KEY, next ? '1' : '0');
    } catch {
      // storage disabled: keep the in-memory value only
    }
    emit();
  }, []);

  return [value, toggle];
}

export function isDutyChartVisible(): boolean {
  return visible;
}
