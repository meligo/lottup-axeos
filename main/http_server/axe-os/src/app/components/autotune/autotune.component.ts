import { Component, OnDestroy } from '@angular/core';
import { lottupNumber } from '../../pipes/lottup-number.pipe';
import { HttpClient, HttpErrorResponse } from '@angular/common/http';
import { Subject, catchError, of, switchMap, takeUntil, timer } from 'rxjs';
import { ToastrService } from 'ngx-toastr';

// Lottup AxeOS: on-device autotune (see main/tasks/autotune_task.c).

export interface IAutotuneResult {
  frequency: number;
  voltage: number;
  ok: boolean;
  hashrate?: number;
  errorPercentage?: number;
  validHashrate?: number;
  power?: number;
  joulesPerTh?: number;
  temp?: number;
  vrTemp?: number;
  note?: string;
  applied: boolean;
}

export interface IAutotuneStatus {
  state: 'idle' | 'running' | 'done' | 'stopped' | 'aborted';
  message: string;
  defaultMaxPower?: number;
  maxPowerLimit?: number;
  powerSupplyCap?: number;   // 80% of the power supply's rating, 0 when none was entered
  chipOffsets?: number[];   // boards with several chips: MHz above or below the common frequency
  profile?: 'max' | 'efficiency';
  // The limits of the run in progress or just finished
  maxPower?: number;
  maxTemp?: number;
  maxVrTemp?: number;
  errorTarget?: number;
  /** The window an advanced run searches in */
  window?: IAutotuneWindow;
  /** What the board allows, and where a run without a window stops */
  range?: IAutotuneWindow & { standardMaxFrequency: number; standardMaxVoltage: number };
  board?: string;
  originalFrequency?: number;
  originalVoltage?: number;
  elapsedSeconds?: number;
  frequency?: number;
  voltage?: number;
  phase?: 'settling' | 'measuring';
  phaseSecondsLeft?: number;
  results: IAutotuneResult[];
  /** The last full run, kept on the miner. Its table comes along while there is no newer run to show. */
  lastRun?: { time: number; profile: string; maxPower: number; results?: IAutotuneResult[] };
  keepTuned?: {
    enabled: boolean;
    pausedBySchedule: boolean;
    pausedByQuiet?: boolean;
    tunedFrequency: number;
    tunedVoltage: number;
    lastAction: string;
    week?: { stepsDown: number; voltageRaises: number; chipSteps: number; lostPercent: number };
  };
}

/** A set of values for the form. A built-in one leaves the power alone unless it lowers it. */
export interface IAutotunePreset {
  name: string;
  builtIn?: boolean;
  profile: 'max' | 'efficiency';
  maxTemp: number;
  maxVrTemp: number;
  errorTarget: number;
  maxPower?: number;
  window?: IAutotuneWindow;
}

const PRESETS_KEY = 'AUTOTUNE_PRESETS';

/** Starting points per board. The limits still decide where a run stops. */
const BUILT_IN_PRESETS: Record<string, IAutotunePreset[]> = {
  NerdOctaxeGamma: [
    { name: 'Silent', builtIn: true, profile: 'efficiency', maxTemp: 62, maxVrTemp: 75, errorTarget: 2, maxPower: 130,
      window: { minFrequency: 500, maxFrequency: 650, minVoltage: 1100, maxVoltage: 1200 } },
    { name: 'Performance', builtIn: true, profile: 'max', maxTemp: 68, maxVrTemp: 80, errorTarget: 3,
      window: { minFrequency: 625, maxFrequency: 750, minVoltage: 1150, maxVoltage: 1250 } },
  ],
  Gamma: [
    { name: 'Silent', builtIn: true, profile: 'efficiency', maxTemp: 60, maxVrTemp: 70, errorTarget: 2, maxPower: 18,
      window: { minFrequency: 450, maxFrequency: 650, minVoltage: 1050, maxVoltage: 1175 } },
    { name: 'Performance', builtIn: true, profile: 'max', maxTemp: 65, maxVrTemp: 80, errorTarget: 3,
      window: { minFrequency: 600, maxFrequency: 800, minVoltage: 1150, maxVoltage: 1250 } },
    { name: 'Overclock (extra cooling)', builtIn: true, profile: 'max', maxTemp: 65, maxVrTemp: 80, errorTarget: 3,
      window: { minFrequency: 750, maxFrequency: 1000, minVoltage: 1200, maxVoltage: 1300 } },
  ],
};

export interface IAutotuneWindow {
  minFrequency: number;
  maxFrequency: number;
  minVoltage: number;
  maxVoltage: number;
}

@Component({
  selector: 'app-autotune',
  templateUrl: './autotune.component.html',
  standalone: false
})
export class AutotuneComponent implements OnDestroy {
  public status?: IAutotuneStatus;
  public busy = false;

  public profile: 'max' | 'efficiency' = 'max';
  public maxTemp = 68;
  public maxVrTemp = 80;
  public maxPower = 25;
  public errorTarget = 3;
  public perChip = true;

  // Advanced: the window to search in
  public advanced = false;
  public window: IAutotuneWindow = { minFrequency: 0, maxFrequency: 0, minVoltage: 0, maxVoltage: 0 };
  public cooled = false;   // the user confirms extra cooling before a run beyond the standard range

  // Presets: the board's own and those the user saved in this browser
  public presetName = '';
  public newPresetName = '';
  public userPresets: IAutotunePreset[] = AutotuneComponent.loadPresets();

  private powerInitialized = false;
  private destroy$ = new Subject<void>();

  constructor(
    private http: HttpClient,
    private toastr: ToastrService,
  ) {
    timer(0, 3000).pipe(
      switchMap(() => this.http.get<IAutotuneStatus>('/api/autotune').pipe(catchError(() => of(undefined)))),
      takeUntil(this.destroy$)
    ).subscribe(status => {
      if (status) this.status = status;
      // Start from what this board can handle, then leave it to the user
      if (status?.defaultMaxPower && !this.powerInitialized) {
        this.powerInitialized = true;
        this.maxPower = status.defaultMaxPower;
      }
    });
  }

  get running(): boolean {
    return this.status?.state === 'running';
  }

  /** The table to show: this run's, or the saved one of the last full run. */
  get rows(): IAutotuneResult[] {
    return this.status?.results?.length ? this.status.results : this.status?.lastRun?.results ?? [];
  }

  /** The limits the rows on screen are held against: those of the run, or for the saved table the ones in the form,
   *  which is what "Use the last run" would pick from. */
  get limits(): { error?: number; power?: number; temp?: number; vrTemp?: number } {
    if (this.showsLastRun) return { error: this.errorTarget, power: this.maxPower, temp: this.maxTemp, vrTemp: this.maxVrTemp };
    return { error: this.status?.errorTarget, power: this.status?.maxPower, temp: this.status?.maxTemp, vrTemp: this.status?.maxVrTemp };
  }

  /** Green inside the limit, red over it, no colour when the limit is not known. */
  limitClass(kind: 'error' | 'power' | 'temp' | 'vrTemp', value?: number): string {
    const limit = this.limits[kind];
    if (!limit || value === undefined || value === null) return '';
    // The power limit counts in whole watts: 33 W allows anything under 34 W.
    const over = kind === 'power' ? value >= Math.floor(limit) + 1 : value > limit;
    return over ? 'text-red-500' : 'text-green-500';
  }

  private static loadPresets(): IAutotunePreset[] {
    try {
      const saved = JSON.parse(localStorage.getItem(PRESETS_KEY) ?? '[]');
      return Array.isArray(saved) ? saved.filter(p => p && typeof p.name === 'string') : [];
    } catch {
      return [];
    }
  }

  get builtInPresets(): IAutotunePreset[] {
    return BUILT_IN_PRESETS[this.status?.board ?? ''] ?? [];
  }

  get selectedPreset(): IAutotunePreset | undefined {
    return [...this.builtInPresets, ...this.userPresets].find(p => p.name === this.presetName);
  }

  /** Fills the form from the chosen preset. A window is cut to what this board allows. */
  applyPreset() {
    const p = this.selectedPreset;
    if (!p) return;
    this.profile = p.profile;
    this.maxTemp = p.maxTemp;
    this.maxVrTemp = p.maxVrTemp;
    this.errorTarget = p.errorTarget;
    if (p.maxPower) {
      // A built-in preset may lower the power, never raise it: that depends on the power supply
      const cap = this.status?.maxPowerLimit || p.maxPower;
      this.maxPower = Math.min(p.maxPower, cap, p.builtIn ? this.maxPower : cap);
    }
    const r = this.status?.range;
    this.advanced = !!p.window && !!r;
    this.cooled = false;
    if (p.window && r) {
      const clamp = (v: number, lo: number, hi: number) => Math.min(Math.max(v, lo), hi);
      this.window = {
        minFrequency: clamp(p.window.minFrequency, r.minFrequency, r.maxFrequency),
        maxFrequency: clamp(p.window.maxFrequency, r.minFrequency, r.maxFrequency),
        minVoltage: clamp(p.window.minVoltage, r.minVoltage, r.maxVoltage),
        maxVoltage: clamp(p.window.maxVoltage, r.minVoltage, r.maxVoltage),
      };
    }
  }

  /** Saves the form as it is now under the typed name; a preset of that name is replaced. */
  savePreset() {
    const name = this.newPresetName.trim().slice(0, 40);
    if (!name || this.builtInPresets.some(p => p.name === name)) return;
    const preset: IAutotunePreset = {
      name, profile: this.profile, maxTemp: this.maxTemp, maxVrTemp: this.maxVrTemp, errorTarget: this.errorTarget, maxPower: this.maxPower,
      ...(this.advanced ? { window: { ...this.window } } : {}),
    };
    this.userPresets = [...this.userPresets.filter(p => p.name !== name), preset];
    localStorage.setItem(PRESETS_KEY, JSON.stringify(this.userPresets));
    this.presetName = name;
    this.newPresetName = '';
  }

  deletePreset() {
    this.userPresets = this.userPresets.filter(p => p.name !== this.presetName);
    localStorage.setItem(PRESETS_KEY, JSON.stringify(this.userPresets));
    this.presetName = '';
  }

  /** Opening the advanced inputs fills them with the range a normal run uses. */
  toggleAdvanced() {
    const r = this.status?.range;
    if (this.advanced && r && !this.window.maxFrequency) {
      this.window = { minFrequency: r.minFrequency, maxFrequency: r.standardMaxFrequency, minVoltage: r.minVoltage, maxVoltage: r.standardMaxVoltage };
    }
  }

  /** Why the window cannot be used, or '' when it can. */
  get windowError(): string {
    const r = this.status?.range;
    const w = this.window;
    if (!this.advanced || !r) return '';
    const whole = [w.minFrequency, w.maxFrequency, w.minVoltage, w.maxVoltage].every(v => Number.isFinite(v) && v > 0);
    if (!whole) return 'Fill in all four values.';
    if (w.minFrequency < r.minFrequency || w.maxFrequency > r.maxFrequency
      || w.minVoltage < r.minVoltage || w.maxVoltage > r.maxVoltage) return 'Outside what this board allows.';
    if (w.minFrequency > w.maxFrequency || w.minVoltage > w.maxVoltage) return 'The lowest value is above the highest.';
    return '';
  }

  /** The window reaches past where a normal run stops. */
  get beyondStandard(): boolean {
    const r = this.status?.range;
    return this.advanced && !!r && (this.window.maxFrequency > r.standardMaxFrequency || this.window.maxVoltage > r.standardMaxVoltage);
  }

  get canStart(): boolean {
    return !this.busy && !this.windowError && (!this.beyondStandard || this.cooled);
  }

  get showsLastRun(): boolean {
    return !this.status?.results?.length && !!this.status?.lastRun?.results?.length;
  }

  start(mode: 'full' | 'quick' | 'saved' = 'full') {
    this.busy = true;
    this.http.post<IAutotuneStatus>('/api/autotune', {
      action: 'start',
      mode,
      profile: this.profile,
      maxTemp: this.maxTemp,
      maxVrTemp: this.maxVrTemp,
      maxPower: this.maxPower,
      errorTarget: this.errorTarget,
      perChip: this.perChip && !!this.status?.chipOffsets,
      ...(this.advanced && mode === 'full' ? { window: this.window } : {}),
    }).subscribe({
      next: status => {
        this.status = status;
        this.busy = false;
        this.toastr.success(mode === 'quick' ? 'Quick re-tune started' : mode === 'saved' ? 'Started from the last run' : 'Autotune started');
      },
      error: (err: HttpErrorResponse) => {
        this.busy = false;
        this.toastr.error(typeof err.error === 'string' && err.error ? err.error : 'Could not start the autotune');
      }
    });
  }

  stop() {
    this.busy = true;
    this.http.post<IAutotuneStatus>('/api/autotune', { action: 'stop' }).subscribe({
      next: status => {
        this.status = status;
        this.busy = false;
        this.toastr.info('Stopping, the original settings will be restored');
      },
      error: () => {
        this.busy = false;
        this.toastr.error('Could not stop the autotune');
      }
    });
  }

  setKeepTuned(enabled: boolean) {
    this.http.post<IAutotuneStatus>('/api/autotune', { action: 'keepTuned', enabled }).subscribe({
      next: status => {
        this.status = status;
        this.toastr.success(enabled ? 'Keep tuned is on' : 'Keep tuned is off');
      },
      error: () => this.toastr.error('Could not change Keep tuned'),
    });
  }

  /** The chips that don't run on the common frequency, if any. */
  get chipOffsets(): number[] {
    const offsets = this.status?.chipOffsets ?? [];
    return offsets.some(o => o !== 0) ? offsets : [];
  }

  formatOffset(mhz: number): string {
    const text = lottupNumber(Math.abs(mhz), '1.0-2');
    return mhz > 0 ? `+${text}` : mhz < 0 ? `-${text}` : text;
  }

  formatDuration(seconds?: number): string {
    if (seconds === undefined) return '';
    const m = Math.floor(seconds / 60);
    const s = Math.floor(seconds % 60);
    return m > 0 ? `${m}m ${s.toString().padStart(2, '0')}s` : `${s}s`;
  }

  ngOnDestroy() {
    this.destroy$.next();
    this.destroy$.complete();
  }
}
