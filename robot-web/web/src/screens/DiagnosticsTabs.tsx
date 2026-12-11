import { cn } from 'cn';
import { NavLink } from 'react-router';

const tabs = [
  { to: '/diagnostics', name: 'Overview' },
  { to: '/diagnostics/sensors', name: 'Sensors' },
];

/** Diagnostics has more than one screen, but only one place in the navigation. */
export function DiagnosticsTabs() {
  return (
    <nav aria-label="Diagnostics" className="flex gap-1 border-b">
      {tabs.map(({ to, name }) => (
        <NavLink
          key={to}
          to={to}
          end
          className={({ isActive }) =>
            cn(
              '-mb-px flex min-h-11 items-center border-b-2 border-transparent px-4 text-sm font-medium text-muted-foreground outline-none hover:text-foreground focus-visible:ring-[3px] focus-visible:ring-ring/50',
              isActive && 'border-primary text-foreground',
            )
          }
        >
          {name}
        </NavLink>
      ))}
    </nav>
  );
}
