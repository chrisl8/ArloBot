import { useState, type ReactNode } from 'react';
import { nameSchema } from '@robot-web/shared';
import { Save } from 'lucide-react';
import { ConfirmButton } from './ConfirmButton';

/** Asks for a name, and whether to replace what already has it. */
export function SaveAs({
  what,
  initial = '',
  taken,
  disabled,
  onSave,
  children,
}: {
  /** For example "map". */
  what: string;
  initial?: string;
  /** The names that exist. */
  taken: string[];
  disabled: boolean;
  onSave: (name: string, replace: boolean) => void;
  /** What the button says. */
  children: ReactNode;
}) {
  const [name, setName] = useState(initial);
  const valid = nameSchema.safeParse(name).success;
  const exists = taken.includes(name);

  return (
    <div className="flex flex-wrap items-center gap-2">
      <input
        aria-label={`Name of the ${what}`}
        placeholder={`Name of the ${what}`}
        autoCapitalize="none"
        autoComplete="off"
        spellCheck={false}
        maxLength={50}
        value={name}
        onChange={(event) => setName(event.target.value)}
        className="h-12 min-w-0 grow rounded-md border bg-transparent px-3 text-base"
      />
      <ConfirmButton
        // Another name is another question.
        key={name}
        about={`replacing the ${what}`}
        question={exists ? `This replaces the saved ${what} ${name}.` : null}
        confirm="Yes, replace it"
        disabled={disabled || !valid}
        onConfirm={() => onSave(name, exists)}
      >
        <Save /> {children}
      </ConfirmButton>
      {name !== '' && !valid && (
        <p className="basis-full text-warning">
          Only use letters, numbers, - and _, and don&apos;t begin with -
        </p>
      )}
    </div>
  );
}
