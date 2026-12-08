import {
  useEffect,
  useEffectEvent,
  useRef,
  useState,
  type PointerEvent,
} from 'react';
import type { Speed } from '@robot-web/shared';
import { cn } from 'cn';
import { toPosition, toSpeed, type Position } from '@/robot/joystick';
import { sendDrive } from '@/robot/useRobot';

const SEND_INTERVAL_MS = 100;

interface Grip {
  pointerId: number;
  /** Fixed while held, so that the robot doesn't swerve if the page layout moves. */
  centerX: number;
  centerY: number;
  radius: number;
}

export function Joystick({ max, disabled }: { max: Speed; disabled: boolean }) {
  /** Null when nobody is holding it. */
  const [position, setPosition] = useState<Position | null>(null);
  const grip = useRef<Grip | null>(null);
  const held = position !== null;

  if (disabled && held) {
    // It has to be touched again, even if driving is soon possible again.
    setPosition(null);
  }

  const send = useEffectEvent(() => {
    if (position) {
      const { linear, angular } = toSpeed(position, max);
      void sendDrive(linear, angular);
    }
  });

  useEffect(() => {
    if (!held) {
      return;
    }
    const letGo = () => setPosition(null);
    send();
    const timer = setInterval(() => send(), SEND_INTERVAL_MS);
    window.addEventListener('blur', letGo);
    document.addEventListener('visibilitychange', letGo);
    return () => {
      clearInterval(timer);
      window.removeEventListener('blur', letGo);
      document.removeEventListener('visibilitychange', letGo);
      // However it ended, including by going to another screen.
      void sendDrive(0, 0);
    };
  }, [held]);

  const move = (event: PointerEvent) => {
    const { current } = grip;
    if (current?.pointerId === event.pointerId) {
      setPosition(
        toPosition(
          event.clientX - current.centerX,
          event.clientY - current.centerY,
          current.radius,
        ),
      );
    }
  };

  const release = (event: PointerEvent) => {
    if (grip.current?.pointerId === event.pointerId) {
      grip.current = null;
      setPosition(null);
    }
  };

  return (
    <div
      role="application"
      aria-label="Joystick"
      aria-disabled={disabled}
      className={cn(
        'relative aspect-square w-full max-w-72 touch-none rounded-full border-2 bg-card select-none',
        disabled ? 'opacity-40' : 'cursor-grab active:cursor-grabbing',
      )}
      onContextMenu={(event) => event.preventDefault()}
      onPointerDown={(event) => {
        if (disabled || held || event.button !== 0) {
          return;
        }
        const box = event.currentTarget.getBoundingClientRect();
        event.currentTarget.setPointerCapture(event.pointerId);
        grip.current = {
          pointerId: event.pointerId,
          centerX: box.x + box.width / 2,
          centerY: box.y + box.height / 2,
          // The knob, 1/3 of the size, stays inside.
          radius: box.width / 3,
        };
        move(event);
      }}
      onPointerMove={(event) => {
        if (held) {
          move(event);
        }
      }}
      onPointerUp={release}
      onPointerCancel={release}
      onLostPointerCapture={release}
    >
      <div
        className="pointer-events-none absolute top-1/3 left-1/3 size-1/3 rounded-full bg-primary shadow-lg"
        style={{
          transform: `translate(${(position?.x ?? 0) * 100}%, ${(position?.y ?? 0) * 100}%)`,
        }}
      />
    </div>
  );
}
