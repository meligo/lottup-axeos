import { ComponentFixture, TestBed } from '@angular/core/testing';
import { FormsModule } from '@angular/forms';
import { NO_ERRORS_SCHEMA } from '@angular/core';
import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { provideToastr } from 'ngx-toastr';

import { AutotuneComponent } from './autotune.component';
import { LottupNumberPipe } from '../../pipes/lottup-number.pipe';
import { LottupDatePipe } from '../../pipes/lottup-date.pipe';

describe('AutotuneComponent', () => {
  let fixture: ComponentFixture<AutotuneComponent>;
  let http: HttpTestingController;

  beforeEach(() => {
    jasmine.clock().install();
    TestBed.configureTestingModule({
      declarations: [AutotuneComponent],
      imports: [FormsModule, LottupNumberPipe, LottupDatePipe],
      providers: [provideHttpClient(), provideHttpClientTesting(), provideToastr()],
      schemas: [NO_ERRORS_SCHEMA],
    });
    http = TestBed.inject(HttpTestingController);
    fixture = TestBed.createComponent(AutotuneComponent);
  });

  afterEach(() => {
    fixture.destroy();
    jasmine.clock().uninstall();
  });

  function poll(status: object) {
    jasmine.clock().tick(3000);
    http.match('/api/autotune').filter(r => !r.cancelled).forEach(r => r.flush({ state: 'idle', message: '', ...status }));
    fixture.detectChanges();
  }

  it("starts from the board's power limit, then leaves it to the user", () => {
    const c = fixture.componentInstance;
    poll({ defaultMaxPower: 160, maxPowerLimit: 200 });
    expect(c.maxPower).toBe(160);
    expect(fixture.nativeElement.textContent).toContain('This board allows up to 200 W');
    c.maxPower = 120;
    poll({ defaultMaxPower: 160, maxPowerLimit: 200 });
    expect(c.maxPower).toBe(120);
  });

  it('shows what Keep tuned did this week and why the power limit is lower', () => {
    poll({ defaultMaxPower: 160, maxPowerLimit: 200, keepTuned: { enabled: true, pausedBySchedule: false, tunedFrequency: 600, tunedVoltage: 1150, lastAction: 'Watching' } });
    expect(fixture.nativeElement.querySelector('[data-testid="kt-week"]')).toBeNull();
    expect(fixture.nativeElement.querySelector('[data-testid="psu-cap"]')).toBeNull();
    poll({ defaultMaxPower: 160, maxPowerLimit: 172.8, powerSupplyCap: 172.8, keepTuned: { enabled: true, pausedBySchedule: false, tunedFrequency: 600, tunedVoltage: 1150, lastAction: 'Watching',
      week: { stepsDown: 34, voltageRaises: 2, chipSteps: 3, lostPercent: 6.04 } } });
    const text = fixture.nativeElement.querySelector('[data-testid="kt-week"]').textContent.replace(/\s+/g, ' ');
    expect(text).toContain('34 steps down for heat or power, 2 voltage raises, 3 single-chip steps down');
    expect(text).toContain('About 6.0% less hashrate');
    expect(fixture.nativeElement.querySelector('[data-testid="psu-cap"]')).not.toBeNull();
  });

  it('shows the limits a running autotune works with', () => {
    poll({ results: [] });
    expect(fixture.nativeElement.querySelector('[data-testid="run-limits"]')).toBeNull();
    poll({ state: 'running', results: [], profile: 'efficiency', mode: 'full', maxPower: 33, maxTemp: 65, maxVrTemp: 80, errorTarget: 2.5,
      frequency: 525, voltage: 1100, phase: 'settling', phaseSecondsLeft: 60, elapsedSeconds: 600, originalFrequency: 681, originalVoltage: 1175 });
    const spans = Array.from(fixture.nativeElement.querySelectorAll('[data-testid="run-limits"] span')).map((e: any) => e.textContent.trim());
    expect(spans).toEqual(['Limits of this run:', 'Max efficiency (J/TH)',
      'at most 33 W, ASIC up to 65 °C, regulator up to 80 °C, ASIC errors up to 2.5%.']);
  });

  it('advanced: sends a search window, refuses a wrong one and asks about cooling beyond the standard range', () => {
    const c = fixture.componentInstance;
    const range = { minFrequency: 400, maxFrequency: 1000, minVoltage: 1000, maxVoltage: 1300, standardMaxFrequency: 800, standardMaxVoltage: 1250 };
    const el = (id: string) => fixture.nativeElement.querySelector(`[data-testid="${id}"]`);
    poll({ results: [] });
    expect(el('advanced')).toBeNull();          // a miner that reports no range
    poll({ results: [], range });
    expect(el('window')).toBeNull();
    el('advanced').click();
    fixture.detectChanges();
    expect(c.window).toEqual({ minFrequency: 400, maxFrequency: 800, minVoltage: 1000, maxVoltage: 1250 });
    expect(el('window-range').textContent).toContain('400 to 1000 MHz and 1000 to 1300 mV');
    expect(c.canStart).toBeTrue();

    c.window = { minFrequency: 700, maxFrequency: 1100, minVoltage: 1150, maxVoltage: 1250 };
    fixture.detectChanges();
    expect(el('window-error').textContent).toContain('Outside what this board allows.');
    expect(el('start').disabled).toBeTrue();
    c.window = { minFrequency: 800, maxFrequency: 700, minVoltage: 1150, maxVoltage: 1250 };
    expect(c.windowError).toBe('The lowest value is above the highest.');

    c.window = { minFrequency: 850, maxFrequency: 1000, minVoltage: 1200, maxVoltage: 1300 };
    fixture.detectChanges();
    expect(el('window-warning').textContent).toContain('Above 800 MHz or 1250 mV');
    expect(el('start').disabled).toBeTrue();     // not before the cooling is confirmed
    el('cooled').click();
    fixture.detectChanges();
    expect(el('start').disabled).toBeFalse();
    el('start').click();
    const sent = http.expectOne(r => r.method === 'POST' && r.url === '/api/autotune');
    expect(sent.request.body.window).toEqual({ minFrequency: 850, maxFrequency: 1000, minVoltage: 1200, maxVoltage: 1300 });
    sent.flush({ state: 'running', message: '', results: [], maxPower: 33, maxTemp: 68, maxVrTemp: 80, errorTarget: 3, window: c.window, range });
    fixture.detectChanges();
    expect(el('run-window').textContent).toContain('850 to 1000 MHz, 1200 to 1300 mV,');

    // The short runs start from the settings of now: no window
    c.start('quick');
    expect(http.expectOne(r => r.method === 'POST' && r.url === '/api/autotune').request.body.window).toBeUndefined();
  });

  it('presets: fills the form from the board\'s own, and keeps the user\'s own in the browser', () => {
    localStorage.removeItem('AUTOTUNE_PRESETS');
    const c = fixture.componentInstance;
    const range = { minFrequency: 400, maxFrequency: 800, minVoltage: 1000, maxVoltage: 1250, standardMaxFrequency: 800, standardMaxVoltage: 1250 };
    const options = () => Array.from(fixture.nativeElement.querySelectorAll('[data-testid="preset"] option')).map((o: any) => o.textContent.trim());
    poll({ results: [], range, board: 'NerdOctaxeGamma', defaultMaxPower: 165, maxPowerLimit: 200 });
    expect(options()).toEqual(['No preset', 'Silent', 'Performance']);

    c.presetName = 'Silent'; c.applyPreset();
    expect([c.profile, c.maxTemp, c.maxVrTemp, c.errorTarget, c.maxPower]).toEqual(['efficiency', 62, 75, 2, 130]);
    expect(c.advanced).toBeTrue();
    expect(c.window).toEqual({ minFrequency: 500, maxFrequency: 650, minVoltage: 1100, maxVoltage: 1200 });
    // Performance leaves the power where the user has it: that depends on the power supply
    c.maxPower = 150; c.presetName = 'Performance'; c.applyPreset();
    expect([c.profile, c.maxPower]).toEqual(['max', 150]);
    expect(c.window).toEqual({ minFrequency: 625, maxFrequency: 750, minVoltage: 1150, maxVoltage: 1250 });
    // Silent never raises the power either
    c.maxPower = 100; c.presetName = 'Silent'; c.applyPreset();
    expect(c.maxPower).toBe(100);

    // The user's own
    c.maxTemp = 64; c.window = { minFrequency: 640, maxFrequency: 720, minVoltage: 1140, maxVoltage: 1200 };
    c.newPresetName = '  Winter  '; c.savePreset();
    fixture.detectChanges();
    expect(options()).toEqual(['No preset', 'Silent', 'Performance', 'Winter']);
    expect(JSON.parse(localStorage.getItem('AUTOTUNE_PRESETS')!)[0].window.maxFrequency).toBe(720);
    c.newPresetName = 'Silent'; c.savePreset();           // a built-in name is not overwritten
    expect(c.userPresets.length).toBe(1);
    c.presetName = 'Performance'; c.applyPreset();
    c.presetName = 'Winter'; c.applyPreset();
    expect([c.maxTemp, c.maxPower, c.window.minFrequency]).toEqual([64, 100, 640]);
    fixture.detectChanges();
    fixture.nativeElement.querySelector('[data-testid="delete-preset"]').click();
    expect(c.userPresets).toEqual([]);
    expect(localStorage.getItem('AUTOTUNE_PRESETS')).toBe('[]');

    // Another board gets its own list; a window is cut to what the board allows
    poll({ results: [], range: { ...range, maxFrequency: 900, maxVoltage: 1250 }, board: 'Gamma', defaultMaxPower: 25, maxPowerLimit: 40 });
    expect(options()).toEqual(['No preset', 'Silent', 'Performance', 'Overclock (extra cooling)']);
    c.presetName = 'Overclock (extra cooling)'; c.applyPreset();
    expect(c.window).toEqual({ minFrequency: 750, maxFrequency: 900, minVoltage: 1200, maxVoltage: 1250 });
    expect(c.canStart).toBeFalse();        // beyond the standard range: the cooling tick is still asked
    localStorage.removeItem('AUTOTUNE_PRESETS');
  });

  it('colours the numbers green inside the limits and red over them', () => {
    const row = { frequency: 675, voltage: 1150, ok: true, hashrate: 998, errorPercentage: 4.3, validHashrate: 955, power: 33.6, joulesPerTh: 20.8, temp: 47, vrTemp: 81, applied: false };
    const stopped = { frequency: 700, voltage: 1175, ok: false, applied: false, note: 'power 34.2 W > 33 W' };
    poll({ state: 'running', results: [row, stopped], maxPower: 33, maxTemp: 65, maxVrTemp: 80, errorTarget: 3 });
    const cells = fixture.nativeElement.querySelectorAll('tbody tr')[0].querySelectorAll('td');
    const colour = (i: number) => cells[i].className.trim();
    expect(colour(2)).toBe('');                  // hashrate has no limit
    expect(colour(3)).toBe('text-red-500');      // 4.3% errors over 3%
    expect(colour(5)).toBe('text-green-500');    // 33.6 W counts as 33 W
    expect(colour(7)).toBe('text-green-500');    // 47 °C under 65 °C
    expect(colour(8)).toBe('text-red-500');      // regulator 81 °C over 80 °C
    expect(fixture.nativeElement.querySelectorAll('[data-testid="row-note"]')[1].className).toContain('text-red-500');
    expect(fixture.componentInstance.limitClass('power', 34)).toBe('text-red-500');

    // The saved table is held against the limits in the form
    const c = fixture.componentInstance;
    poll({ results: [], lastRun: { time: 1798500000, profile: 'max', maxPower: 165, results: [{ ...row, power: 164.5, vrTemp: 47 }] } });
    c.maxPower = 165; c.maxTemp = 68; c.maxVrTemp = 80; c.errorTarget = 3;
    fixture.detectChanges();
    const saved = () => Array.from(fixture.nativeElement.querySelectorAll('tbody tr')[0].querySelectorAll('td')).map((td: any) => td.className.trim());
    expect([saved()[3], saved()[5], saved()[7], saved()[8]]).toEqual(['text-red-500', 'text-green-500', 'text-green-500', 'text-green-500']);
    c.maxPower = 150; c.maxTemp = 45; c.errorTarget = 5;
    fixture.detectChanges();
    expect([saved()[3], saved()[5], saved()[7]]).toEqual(['text-green-500', 'text-red-500', 'text-red-500']);
  });

  it('shows the saved table of the last full run after a restart, and can start from it', () => {
    const c = fixture.componentInstance;
    poll({ results: [] });
    expect(fixture.nativeElement.querySelector('[data-testid="last-run"]')).toBeNull();
    expect(fixture.nativeElement.querySelector('[data-testid="from-last-run"]')).toBeNull();

    const row = { frequency: 675, voltage: 1175, ok: true, hashrate: 10953, errorPercentage: 2, validHashrate: 10731, power: 164.5, joulesPerTh: 15.3, temp: 60, vrTemp: 48, applied: true };
    poll({ results: [], lastRun: { time: 1798500000, profile: 'max', maxPower: 165, results: [row] } });
    expect(c.rows.length).toBe(1);
    expect(fixture.nativeElement.querySelector('[data-testid="last-run"]').textContent).toContain('165 W');
    expect(fixture.nativeElement.querySelector('table').textContent).toContain('675');

    fixture.nativeElement.querySelector('[data-testid="from-last-run"]').click();
    const sent = http.expectOne(r => r.method === 'POST' && r.url === '/api/autotune');
    expect(sent.request.body.mode).toBe('saved');
    // A run of its own replaces the saved table on the page
    sent.flush({ state: 'running', message: '', results: [{ ...row, frequency: 600, applied: false }], lastRun: { time: 1798500000, profile: 'max', maxPower: 165 } });
    fixture.detectChanges();
    expect(c.rows[0].frequency).toBe(600);
    expect(fixture.nativeElement.querySelector('[data-testid="last-run"]')).toBeNull();
  });

  it('offers a frequency per chip only on a board with several chips', () => {
    const c = fixture.componentInstance;
    poll({});
    expect(fixture.nativeElement.textContent).not.toContain('Give each chip its own frequency');
    c.start();
    expect(http.expectOne(r => r.method === 'POST').request.body.perChip).toBe(false);

    poll({ chipOffsets: [0, 0, 0, 0, 0, 0, 0, 0] });
    expect(fixture.nativeElement.textContent).toContain('Give each chip its own frequency');
    expect(fixture.nativeElement.textContent).not.toContain('Each chip against the common frequency');
    c.start();
    expect(http.expectOne(r => r.method === 'POST').request.body.perChip).toBe(true);
    c.perChip = false;
    c.start();
    expect(http.expectOne(r => r.method === 'POST').request.body.perChip).toBe(false);
  });

  it('shows how far each chip is from the common frequency', () => {
    poll({ chipOffsets: [6.25, 0, -12.5, 0] });
    const values = [...fixture.nativeElement.querySelectorAll('span.mr-3')].map((e: Element) => e.textContent?.trim());
    expect(fixture.nativeElement.textContent).toContain('Each chip against the common frequency (MHz):');
    expect(values).toEqual(['+6.25', '0', '-12.5', '0']);
  });

  it('keeps 25 W when the firmware sends no limit', () => {
    poll({});
    expect(fixture.componentInstance.maxPower).toBe(25);
    expect(fixture.nativeElement.textContent).not.toContain('This board allows');
  });
});
