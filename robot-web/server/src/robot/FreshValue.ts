/** A value that goes back to null when it stops being updated. */
export class FreshValue<T> {
  #value: T | null = null;
  #timer: NodeJS.Timeout | undefined;
  readonly #timeout: number;
  readonly #onChange: () => void;

  constructor(timeout: number, onChange: () => void) {
    this.#timeout = timeout;
    this.#onChange = onChange;
  }

  get value(): T | null {
    return this.#value;
  }

  set(value: T): void {
    clearTimeout(this.#timer);
    this.#timer = setTimeout(() => this.clear(), this.#timeout);
    this.#value = value;
    this.#onChange();
  }

  clear(): void {
    clearTimeout(this.#timer);
    this.#value = null;
    this.#onChange();
  }
}
