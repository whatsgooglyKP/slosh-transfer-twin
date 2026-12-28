export type SuccessRule = {
  flag?: boolean;
  metric_a_max?: number;
  metric_a_min?: number;
  metric_b_max?: number;
  metric_b_min?: number;
  metric_c_min?: number;
  transferred_min?: number;
  transferred_max?: number;
  peak_lateral_max?: number;
  peak_slosh_max?: number;
  peak_slosh_min?: number;
  clearance_max?: number;
  require_valid?: boolean;
  clearance_min?: number;
  separation_rate_min?: number;
  metric_c_max?: number;
};

export type SimLike = {
  flag?: boolean;
  metric_a?: number;
  metric_b?: number;
  metric_c?: number;
  transferred_kg?: number;
  peak_lateral_load_n?: number;
  peak_abs_slosh_rad?: number;
  any_invalid_regime?: boolean;
  final_clearance_m?: number;
  final_separation_rate_mps?: number;
};

export function evaluateSuccess(result: SimLike, rule: SuccessRule): boolean {
  if (rule.flag !== undefined && Boolean(result.flag) !== rule.flag) return false;
  if (rule.metric_a_max !== undefined && (result.metric_a ?? Infinity) > rule.metric_a_max) return false;
  if (rule.metric_a_min !== undefined && (result.metric_a ?? -Infinity) < rule.metric_a_min) return false;
  if (rule.metric_b_max !== undefined && (result.metric_b ?? Infinity) > rule.metric_b_max) return false;
  if (rule.metric_b_min !== undefined && (result.metric_b ?? -Infinity) < rule.metric_b_min) return false;
  if (rule.metric_c_min !== undefined && (result.metric_c ?? -Infinity) < rule.metric_c_min) return false;
  if (rule.transferred_min !== undefined && (result.transferred_kg ?? -Infinity) < rule.transferred_min) return false;
  if (rule.transferred_max !== undefined && (result.transferred_kg ?? Infinity) > rule.transferred_max) return false;
  if (rule.peak_lateral_max !== undefined && (result.peak_lateral_load_n ?? Infinity) > rule.peak_lateral_max) return false;
  if (rule.peak_slosh_max !== undefined && (result.peak_abs_slosh_rad ?? Infinity) > rule.peak_slosh_max) return false;
  if (rule.peak_slosh_min !== undefined && (result.peak_abs_slosh_rad ?? -Infinity) < rule.peak_slosh_min) return false;
  if (rule.require_valid && result.any_invalid_regime) return false;
  if (rule.clearance_min !== undefined && (result.final_clearance_m ?? -Infinity) < rule.clearance_min) return false;
  if (rule.clearance_max !== undefined && (result.final_clearance_m ?? Infinity) > rule.clearance_max) return false;
  if (rule.separation_rate_min !== undefined &&
      (result.final_separation_rate_mps ?? -Infinity) < rule.separation_rate_min) {
    return false;
  }
  if (rule.metric_c_max !== undefined && (result.metric_c ?? Infinity) > rule.metric_c_max) return false;
  return true;
}

export function nextUnlocked(completed: string[], order: string[]): string[] {
  const unlocked = new Set<string>();
  if (order.length > 0) unlocked.add(order[0]);
  for (let i = 0; i < order.length - 1; i += 1) {
    const prefixDone = order.slice(0, i + 1).every((id) => completed.includes(id));
    if (prefixDone) unlocked.add(order[i + 1]);
  }
  return order.filter((id) => unlocked.has(id));
}
