import { describe, expect, it } from "vitest";
import { evaluateSuccess, nextUnlocked } from "./score";

describe("evaluateSuccess", () => {
  it("passes only when every explicit tolerance is met", () => {
    const rule = { transferred_min: 780, transferred_max: 900, require_valid: true };
    expect(evaluateSuccess({ transferred_kg: 840, any_invalid_regime: false }, rule)).toBe(true);
    expect(evaluateSuccess({ transferred_kg: 1920, any_invalid_regime: false }, rule)).toBe(false);
    expect(evaluateSuccess({ transferred_kg: 840, any_invalid_regime: true }, rule)).toBe(false);
  });

  it("requires the process flag when the scenario asks for it", () => {
    expect(evaluateSuccess({ flag: true }, { flag: true })).toBe(true);
    expect(evaluateSuccess({ flag: false }, { flag: true })).toBe(false);
  });
});

describe("nextUnlocked", () => {
  const order = ["a", "b", "c"];
  it("starts with only the first stage", () => {
    expect(nextUnlocked([], order)).toEqual(["a"]);
  });
  it("unlocks the next stage only after the previous one is completed", () => {
    expect(nextUnlocked(["a"], order)).toEqual(["a", "b"]);
    expect(nextUnlocked(["b"], order)).toEqual(["a"]);
  });
});
