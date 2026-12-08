import type { ReactNode } from 'react';
import { BatteryLow, BatteryMedium } from 'lucide-react';
import { cn } from 'cn';
import { useRobot } from '@/robot/useRobot';

type Tone = 'ok' | 'warning' | 'danger' | 'unknown';

const dotColors: Record<Tone, string> = {
  ok: 'bg-ok',
  warning: 'bg-warning',
  danger: 'bg-destructive',
  unknown: 'bg-muted-foreground',
};

function Item({ tone, children }: { tone: Tone; children: ReactNode }) {
  return (
    <span className="flex items-center gap-1.5 whitespace-nowrap">
      <span className={cn('size-2 rounded-full', dotColors[tone])} />
      {children}
    </span>
  );
}

export function StatusStrip() {
  const { connected, state } = useRobot();
  const status = state?.status;
  const stopped = state?.stop.confirmed;
  const BatteryIcon = status?.robot_battery_low ? BatteryLow : BatteryMedium;

  return (
    <header
      aria-label="Status"
      className="flex flex-wrap items-center gap-x-4 gap-y-1 border-b bg-card px-4 pt-[max(0.625rem,env(safe-area-inset-top))] pb-2.5 text-sm"
    >
      {!connected ? (
        <Item tone="danger">Not connected</Item>
      ) : state?.rosConnected ? (
        <Item tone="ok">ROS running</Item>
      ) : (
        <Item tone="unknown">{state ? 'ROS not running' : 'Connecting'}</Item>
      )}
      <Item
        tone={
          typeof stopped !== 'boolean' ? 'unknown' : stopped ? 'warning' : 'ok'
        }
      >
        {typeof stopped !== 'boolean'
          ? 'Stop unknown'
          : stopped
            ? 'Stopped'
            : 'Ready'}
      </Item>
      <span
        className={cn(
          'ml-auto flex items-center gap-1 whitespace-nowrap tabular-nums',
          status?.robot_battery_low && 'font-semibold text-warning',
        )}
      >
        <BatteryIcon className="size-5" aria-label="Battery" />
        {status ? `${status.robot_battery_level.toFixed(1)} V` : '– V'}
      </span>
      {state?.simulated && (
        <span className="rounded-md border border-primary/50 px-1.5 text-primary">
          Simulated
        </span>
      )}
    </header>
  );
}
