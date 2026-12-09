import { useState, type ComponentProps, type ReactNode } from 'react';
import { Button } from '@/components/ui/button';

/** Asks first, if there is a question. This is not a dialog, because that would cover STOP. */
export function ConfirmButton({
  question,
  about,
  confirm,
  onConfirm,
  children,
  ...button
}: {
  /** Null if there is nothing to lose. */
  question: string | null;
  /** Names the question for screen readers. */
  about: string;
  confirm: string;
  onConfirm: () => void;
  children: ReactNode;
} & Pick<
  ComponentProps<typeof Button>,
  'disabled' | 'aria-label' | 'variant'
>) {
  const [asking, setAsking] = useState(false);

  if (!asking || question === null) {
    return (
      <Button
        size="lg"
        className="h-12"
        variant="outline"
        {...button}
        onClick={() => (question === null ? onConfirm() : setAsking(true))}
      >
        {children}
      </Button>
    );
  }
  return (
    <div
      role="group"
      aria-label={`Confirm ${about}`}
      className="flex basis-full flex-col gap-3"
    >
      <p>{question}</p>
      {/* Cancel comes first, where the button usually was, so that a double tap does nothing. */}
      <div className="flex gap-2">
        <Button
          size="lg"
          className="h-12"
          variant="outline"
          onClick={() => setAsking(false)}
        >
          Cancel
        </Button>
        <Button
          size="lg"
          className="h-12"
          variant="destructive"
          disabled={button.disabled}
          onClick={() => {
            setAsking(false);
            onConfirm();
          }}
        >
          {confirm}
        </Button>
      </div>
    </div>
  );
}
