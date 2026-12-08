import { Activity, Gamepad2, ListChecks, Map } from 'lucide-react';
import { cn } from 'cn';
import { NavLink, Outlet } from 'react-router';
import { StatusStrip } from './StatusStrip';
import { StopControls } from './StopControls';

const screens = [
  { to: '/drive', name: 'Drive', Icon: Gamepad2 },
  { to: '/map', name: 'Map', Icon: Map },
  { to: '/tasks', name: 'Tasks', Icon: ListChecks },
  { to: '/diagnostics', name: 'Diagnostics', Icon: Activity },
];

/** On a phone STOP and the navigation are at the bottom. On a wide screen they are at the side. */
export function Layout() {
  return (
    <div className="flex h-dvh flex-col md:grid md:grid-cols-[17rem_1fr] md:grid-rows-[auto_1fr]">
      <div className="md:col-start-2">
        <StatusStrip />
      </div>
      <main className="min-h-0 grow overflow-y-auto p-4 md:col-start-2 md:p-6">
        <Outlet />
      </main>
      <div className="flex flex-col gap-2 border-t bg-card p-3 pb-[max(0.5rem,env(safe-area-inset-bottom))] md:col-start-1 md:row-span-2 md:row-start-1 md:flex-col-reverse md:justify-between md:border-t-0 md:border-r md:pb-3">
        <StopControls />
        <nav aria-label="Screens" className="flex gap-1 md:flex-col">
          {screens.map(({ to, name, Icon }) => (
            <NavLink
              key={to}
              to={to}
              className={({ isActive }) =>
                cn(
                  'flex min-h-12 flex-1 flex-col items-center justify-center gap-0.5 rounded-lg text-xs font-medium text-muted-foreground outline-none hover:text-foreground focus-visible:ring-[3px] focus-visible:ring-ring/50 md:flex-none md:flex-row md:justify-start md:gap-3 md:px-3 md:text-sm',
                  isActive && 'bg-accent text-foreground',
                )
              }
            >
              <Icon className="size-5" />
              {name}
            </NavLink>
          ))}
        </nav>
      </div>
    </div>
  );
}
