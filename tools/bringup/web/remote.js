/* Remote Atlas is read-only. Every value comes from the separately validated RF snapshot. */
'use strict';
(() => {
  const uid=a=>a?.some(Boolean)?a.map(n=>n.toString(16).padStart(8,'0').toUpperCase()).join('-'):'—';
  const pct=(n,d)=>d?100*n/d:null;
  const elapsed=(a,b)=>(a-b)>>>0;
  const statusNames=['OK','NULL','ARGUMENT','BUSY','NOT READY','TIMEOUT','IO ERROR','IDENTITY','CRC','PROTOCOL','NACK','OVERFLOW','UNSUPPORTED','STATE'];
  function presentation(v,usable){
    const r=v.remote,d=r?.data;
    const supported=v.hello?.remote_telemetry===1;
    const local=v.mode==='live'&&usable&&supported&&!!v.status&&elapsed(v.status.ms,v.status.owner_ms)<=500;
    const envelope=local&&!!r&&Number.isFinite(v.remote_age_ms)&&v.remote_age_ms>=0&&v.remote_age_ms<=2500&&elapsed(r.ms,r.owner_ms)<=500;
    const receivedAge=r?elapsed(r.ms,r.received_ms)+(v.remote_age_ms||0):null;
    const fresh=envelope&&r.available===1&&!!d&&receivedAge<3500;
    const label=!supported?'Firmware 1.5.0 required':!local?'Gateway unavailable':!r?'Waiting for radio telemetry':
      !envelope?'Gateway telemetry stale':fresh?'Receiving · remote Atlas':d?'Remote data stale':'Waiting for remote Atlas';
    const extra=fresh?receivedAge+r.assembly_ms:Infinity;
    const ageAtCapture=stamp=>d?elapsed(d.ms,stamp):null;
    const recent=(stamp,limit)=>fresh&&ageAtCapture(stamp)+extra<=limit;
    const flight=d?.profile==='flight';
    const sensor=(index,key)=>fresh&&(flight||(!!(d.attempted&(1<<index))&&d.init[index]===0&&d.count[index]>0))&&
      [0,4].includes(d.sample_status[index])&&recent(d[key].t,3000);
    const adc=fresh&&!flight&&d.power.available&&d.power.status===0&&d.power.count>0&&recent(d.power.t,3000);
    const gnss=fresh&&flight?d.gnss.t>0&&recent(d.gnss.t,4000):fresh&&!!(d.attempted&32)&&d.init[6]===0&&d.init[7]===0&&d.gnss.frames>0&&recent(d.gnss.t,4000);
    const fix=gnss&&[3,4].includes(d.gnss.fix)&&!!(d.gnss.flags&1)&&Number.isFinite(d.gnss.lat_e7)&&
      Number.isFinite(d.gnss.lon_e7)&&Math.abs(d.gnss.lat_e7)<=900000000&&Math.abs(d.gnss.lon_e7)<=1800000000;
    return {r,d,supported,local,envelope,receivedAge,fresh,flight,label,extra,ageAtCapture,recent,sensor,adc,gnss,fix,
      loss:r?pct(r.stats.missing_packets,r.stats.expected_packets):null,
      crc:r?pct(r.stats.crc_errors,r.stats.rx_packets+r.stats.crc_errors):null};
  }
  const vector=(values,scale,unit)=>values?.every(Number.isFinite)?values.map(n=>number(n/scale,3)).join(' / ')+' '+unit:'—';
  const phaseNames=['PAD','BOOST','COAST','DESCENT','LANDED'];
  const reasonNames=['—','boost (ADXL > 5 g)','burnout (ADXL < 1 g)','barometer descending 10 s','coast timeout 60 s',
    'altitude steady 10 s','descent timeout 15 min'];
  const finNames=['OFF','ACTIVE','LOW AIRSPEED','INVALID INPUT','NOT CONFIGURED','ESTIMATE UNCERTAIN'];
  const faultNames=['none','startup','board service','sensor sample','sensor stale','IO stalled','application stalled',
    'application deadline','IO deadline','stack margin','watchdog','assert','stack overflow','scheduler','output service'];
  const scaled=(n,s,dp,unit)=>Number.isFinite(n)?number(n/s,dp)+' '+unit:'—';
  /* Flight image (profile 2): launch readiness first, then phase, outputs and estimator detail. */
  function renderFlight(m){
    const f=m.fresh&&m.flight?m.d.flight:null,badge=$('remote-ready');
    const ready=!!f&&f.cal_ready===1&&f.phase===0&&f.outputs_permitted===1;
    badge.textContent=!m.flight?'Not a flight image':!f?'No fresh flight data':ready?'READY TO LAUNCH':
      f.phase!==0?phaseNames[f.phase]:f.cal_ready?'NOT READY · outputs blocked':`NOT READY · calibrating ${f.cal_progress}%`;
    badge.className='badge '+(ready?'live':f?'error':'');
    const p=f?.adxl_pad_mg,padMag=p?.every(Number.isFinite)?Math.hypot(...p):null;
    const fault=n=>faultNames[n]??String(n);
    details('remote-flight',f?[
      ['Calibration',`${f.cal_ready?'READY':'not ready'} · ${f.cal_progress}% · ${f.still?'still':'MOVING'} (${number(f.still_ms/1000,1)} s still) · Fusion ${f.cal_converged?'converged':'converging'}`],
      ['Phase',`${f.phase===0&&!f.cal_ready?'CALIBRATING (PAD)':phaseNames[f.phase]} for ${number(f.phase_ms/1000,1)} s · last change: ${reasonNames[f.reason]}`],
      ['Apogee',f.apogee_ms&&f.launch_ms?`${scaled(f.max_altitude_cm,100,1,'m')} at T+${number(elapsed(f.apogee_ms,f.launch_ms)/1000,1)} s${f.phase>=3?'':' (so far)'}`:'—'],
      ['GPS',m.fix?`${number(m.d.gnss.lat_e7/1e7,7)}, ${number(m.d.gnss.lon_e7/1e7,7)} · ${m.d.gnss.sv} satellites · ±${number(m.d.gnss.hacc_mm/1000,1)} m`:m.gnss?`no 3D fix · ${m.d.gnss.sv} satellites`:'no receiver data'],
      ['Outputs',`${f.outputs_permitted?'permitted':'BLOCKED ('+fault(f.output_block)+')'} · ${f.signal_off?'servo signal OFF':'servos held'} · enabled mask 0x${f.pwm_mask.toString(16).toUpperCase()}`],
      ['Servo pulses PWM 3 / 4 / 5 / 6',[2,3,4,5].map(i=>f.pulse_us[i]+' µs').join(' / ')],
      ['Flight program',f.ground_test?`GROUND TEST · no flight stages · control ${f.ground_armed?'ARMED: turn or tilt the rocket by hand':'not armed yet (keep still, nose up)'} (build\\FinGroundTest)`:
        f.roll_control?'ROLL CONTROL ON · four fin tabs stop the roll in coast (build\\Release)':'HOLD STRAIGHT · fin tabs fixed at 0° in flight (build\\ReleaseNeutral)'],
      ['Pad fin check',f.fin_check?`NOW: fin ${f.fin_check_fin} (PWM ${[3,4,5,6][f.fin_check_fin]}) at +5° · trailing edge counterclockwise from above`:f.fin_check_done?'done':'waiting for PWM'],
      ['Fin tabs 0 / 1 / 2 / 3',`${finNames[f.fin_state]??f.fin_state} · ${vector(f.deflection_mdeg,1000,'°')}${f.saturated?' · SATURATED':''}${f.rate_limited?' · rate limited':''} · ${f.tilt_active?'roll + pitch/yaw':'roll only'}`],
      ['Moment requested (X / roll / Z)',vector(f.moment_requested_mnm,1000,'N·m')],
      ['Moment from CFD at the tabs',`${vector(f.moment_cfd_mnm,1000,'N·m')} · roll disturbance ${scaled(f.disturbance_mrad_s2,1000,2,'rad/s²')}`],
      ['Control inputs: airspeed / altitude MSL',`${scaled(f.control_airspeed_cm_s,100,1,'m/s')}${f.airspeed_clamped?' (outside CFD)':''} / ${scaled(f.control_altitude_msl_dm,10,0,'m')}${f.altitude_clamped?' (outside CFD)':''}`],
      ['Control compute (480 MHz)',`step ${f.control_cycles} / worst ${f.control_cycles_max} cycles · probe ×${f.compute_stress}: ${f.stress_cycles} / worst ${f.stress_cycles_max} cycles = ${number(f.stress_cycles_max/480,1)} µs · EKF worst ${number(f.ekf.cycles_max/480,1)} µs of 10000`],
      ['SD log',(s=>!s.card?'NO CARD · not logging':!s.mounted?'card not mounted · not logging':!s.logging?'finding log file…':
        `FLT${String(s.file).padStart(4,'0')}.BIN · ${s.written} records · ${s.failed} failed · ${s.dropped} dropped`)(m.d.sd)],
      ['EKF',`${f.ekf.aligned?'aligned':'NOT aligned (keep still, nose up)'}${f.ekf.still?' · still':''} · tilt σ ${number(f.ekf.tilt_std_ddeg/10,1)}° · airspeed σ ${number(f.ekf.airspeed_std_cm_s/100,1)} m/s · using ${['baro','gnss','mag'].filter(k=>f.ekf[k]).join(', ')||'IMU only'}${f.ekf.clipped?' · ACCEL CLIPPED (ADXL375 used)':''}${f.phase?` · ${f.ready_at_launch?'aligned':'NOT aligned'} at launch`:''}`],
      ['EKF vertical speed',scaled(f.ekf.velocity_up_cm_s,100,1,'m/s')],
      ['Altitude / climb / max',`${scaled(f.altitude_cm,100,1,'m')} / ${scaled(f.climb_cm_s,100,1,'m/s')} / ${scaled(f.max_altitude_cm,100,1,'m')}`],
      ['ADXL375 |a| / speed along nose',`${scaled(f.accel_mg,1000,2,'g')} / ${scaled(f.speed_cm_s,100,1,'m/s')}`],
      ['ADXL375 pad reading',padMag===null?'—':`${number(padMag,0)} mg (expect about 1000)`],
      ['Body rates X / roll / Z',vector(f.body_rate_mdps,1000,'°/s')],
      ['Nose axis (IMU)',vector(f.nose_milli,1000,'')],
      ['Gyro bias (EKF)',vector(f.gyro_bias_mdps,1000,'°/s')],
      ['Supervisor fault',fault(f.fault)],
      ['Errors: sampling / service / IO late / app late',f.errors.join(' / ')],
      ['IMU samples / gaps / accel saturations / mag used',`${f.samples} / ${f.gaps} / ${f.accel_saturated} / ${f.mag_used}`],
      ['Control step last / worst',`${f.step_us} / ${f.step_max_us} µs of 10000`]
    ]:[['Flight state',m.flight?'Waiting for a fresh snapshot':'Shown when the remote board runs the flight image']]);
  }
  function render(v,usable){
    const m=presentation(v,usable),r=m.r,d=m.d,c=r?.stats;
    renderFlight(m);
    const badge=$('remote-status');badge.textContent=m.label;badge.className='badge '+(m.fresh?'live':m.local?'error':'');
    $('remote-identity').textContent=r?.peer.some(Boolean)?`Remote ${uid(r.peer)} · via ${v.port||'USB'} / ${uid(r.gateway)}`:'Power both Atlas boards. The remote board can run on battery alone.';
    $('remote-source').textContent=m.fresh?`${d.version} · ${m.flight?'Flight':d.profile==='servo_bench'?'ServoBench':'Bringup'} · snapshot #${r.sequence} · source uptime ${number(d.ms/1000,1)} s`:
      m.d?'Last received identity retained; measurements are hidden until fresh data arrives.':'Automatic, read-only telemetry · both boards require firmware 1.5.0.';
    metric('remote-age',m.envelope&&d?m.receivedAge:null,'ms',0);
    metric('remote-rate',m.envelope?c.payload_bps:null,'B/s',0);
    metric('remote-loss',m.envelope?m.loss:null,'%',2);
    metric('remote-crc',m.envelope?m.crc:null,'%',2);
    $('remote-loss-detail').textContent=c?`${c.missing_packets} missing / ${c.expected_packets} expected packets`:'Awaiting completed batches';
    $('remote-crc-detail').textContent=c?`${c.crc_errors} rejected / ${c.rx_packets+c.crc_errors} framed packets`:'CRC-32 checked on every packet';
    const enabled=m.envelope&&!v.pending&&!v.batch?.length&&!v.updating&&!v.blocked;
    $('remote-pause').disabled=!enabled||!r.streaming;
    $('remote-resume').disabled=!enabled||!!r.streaming||!r.tx_ready;
    $('remote-local-stream').textContent=!m.envelope?'Awaiting gateway telemetry':!r.tx_ready?'Gateway boot identifier unavailable; its broadcast is disabled':
      r.streaming?'This USB-connected Atlas also broadcasts its own readings.':'This USB-connected Atlas has paused its own broadcast; reception continues.';
    const rows=[];
    if(d){
      for(const [label,index,key,value] of [
        ['ADXL375 acceleration',0,'adxl',vector(d.adxl.mg,1000,'g')],
        ['LSM6 acceleration',1,'lsm',vector(d.lsm.mg,1000,'g')],
        ['LSM6 angular rate',1,'lsm',vector(d.lsm.mdps,1000,'°/s')],
        ...(m.flight?[]:[['LSM6 temperature',1,'lsm',number(d.lsm.temp_cc===null?null:d.lsm.temp_cc/100,2)+' °C']]),
        ['MMC5983 magnetic field',2,'mmc',vector(d.mmc.nt,1000,'µT')],
        ['MS5611 pressure / temperature',3,'baro',`${number(d.baro.pa===null?null:d.baro.pa/100,2)} hPa / ${number(d.baro.temp_cc===null?null:d.baro.temp_cc/100,2)} °C`]
      ]){
        const ok=m.sensor(index,key),state=!m.fresh?'STALE':m.flight?(ok?'CURRENT':statusNames[d.sample_status[index]]??'NO FRESH SAMPLE'):
          !(d.attempted&(1<<index))?'NOT STARTED':d.init[index]?statusNames[d.init[index]]:ok?'CURRENT':'NO FRESH SAMPLE';
        rows.push([label,state,`${m.ageAtCapture(d[key].t)} ms`,ok?value:'—']);
      }
      if(!m.flight)for(const [i,label,field,scale,unit] of [[0,'BNO085 acceleration','accel_mm_s2',1000,'m/s²'],[1,'BNO085 angular rate','gyro_mrad_s',1000,'rad/s'],[2,'BNO085 magnetic field','mag_nt',1000,'µT'],[3,'BNO085 quaternion W/X/Y/Z','q_ppm',1e6,'']]){
        const ok=m.fresh&&d.init[4]===0&&d.init[5]===0&&d.bno.count[i]>0&&m.recent(d.bno.t[i],3000);
        rows.push([label,!m.fresh?'STALE':d.init[4]?statusNames[d.init[4]]:ok?'CURRENT · accuracy '+d.bno.accuracy[i]:'NO FRESH SAMPLE',`${m.ageAtCapture(d.bno.t[i])} ms`,ok?vector(d.bno[field],scale,unit):'—']);
      }
    }
    $('remote-sensors').innerHTML=rows.length?rows.map(a=>'<tr>'+a.map(x=>'<td>'+esc(x)+'</td>').join('')+'</tr>').join(''):'<tr><td colspan="4">Waiting for a complete, checked remote snapshot.</td></tr>';
    const g=m.gnss?d.gnss:null;
    details('remote-gnss',[
      ['Position',m.fix?'3D fix':g?'Receiver reporting; no valid 3D fix':'No fresh receiver data'],
      ['Latitude',m.fix?number(g.lat_e7/1e7,7)+'°':'—'],['Longitude',m.fix?number(g.lon_e7/1e7,7)+'°':'—'],
      ['MSL altitude',m.fix&&Number.isFinite(g.h_msl_mm)?number(g.h_msl_mm/1000,3)+' m':'—'],
      ['Horizontal accuracy',m.fix?number(g.hacc_mm/1000,3)+' m':'—'],['Satellites',g?g.sv:'—'],
      ['GNSS time of week',g?g.tow_ms+' ms':'—'],
      ...(m.flight?[]:[['PPS count / period',g?`${g.pps_count} / ${g.pps_us} µs`:'—'],
        ['NAV frames / checksum errors',g?`${g.frames} / ${g.crc_errors}`:'—'],
        ['UART errors / dropped bytes',g?`${g.uart_errors} / ${g.dropped}`:'—']])]);
    const p=d?.power;
    $('remote-rails').innerHTML=['3V3_SYS','8V4_PWM','5V_SYS','VIN_PROT','ARMED FEED','CONTINUITY 1','CONTINUITY 2','CONTINUITY 3','CONTINUITY 4','CONTINUITY 5'].map((name,i)=>{
      const ok=m.adc&&!!(p.valid&(1<<i));
      return `<div class="rail"><small>${name}</small><strong>${number(ok?p.mv[i]/1000:null,3)} <small>V</small></strong><em>RAW ${ok?p.raw[i]:'—'}</em></div>`;
    }).join('');
    $('remote-adc-detail').textContent=m.adc?`VDDA ${p.vdda_mv} mV · MCU ${p.temp_c} °C · ${p.count} scans · ${p.adc_errors} ADC errors`:'No fresh valid ADC snapshot.';
    const health=m.fresh&&!m.flight?d:null;
    if(m.flight)details('remote-health',[['Board condition','See Flight state above; the flight image reports faults and errors there.']]);
    else details('remote-health',[
      ['Sensor startup',health?(health.startup?'Completed; see individual sensor states':'In progress'):'—'],
      ['Supervisor fault',health?health.fault:'—'],['Switch SW2',health?(health.gpio.switch?'ON':'OFF'):'—'],
      ['PWM enabled mask',health?'0x'+health.gpio.pwm.toString(16).toUpperCase():'—'],
      ['Stabilization',health?(health.stabilization.active?'Active':health.stabilization.enabled?'Enabled / waiting':'Off'):'—'],
      ['SD card / mounted',health?`${health.sd.card?'Present':'Absent'} / ${health.sd.mounted?'Yes':'No'}`:'—'],
      ['Power events / storage errors',health?`${health.power.power_events} / ${health.sd.errors}`:'—'],
      ['Direct sensor errors',health?health.errors.join(' / '):'—'],
      ['BNO IO / protocol errors',health?`${health.bno.io_errors} / ${health.bno.protocol_errors}`:'—'],
      ['Reset flags',health?'0x'+health.power.reset_flags.toString(16).toUpperCase():'—']]);
    details('remote-transport',[
      ['Payload / received packet bytes',m.envelope?`${c.payload_bps} / ${c.rx_bps} B/s`:'—'],
      ['Received packets',m.envelope?`${c.rx_pps} packets/s · ${c.rx_packets} total`:'—'],
      ['Complete / lost snapshots',c?`${c.good_batches} / ${c.lost_batches}`:'—'],
      ['Repaired snapshots / packets',c?`${c.recovered_batches} / ${c.recovered_packets}`:'—'],
      ['Whole-snapshot CRC failures',c?c.batch_crc_errors:'—'],
      ['Duplicates / old packets',c?`${c.duplicates} / ${c.old_packets}`:'—'],
      ['Unsupported headers / other peers',c?`${c.header_errors} / ${c.foreign_packets}`:'—'],
      ['Observed peer sessions',c?c.sessions:'—'],['Peer boot ID',r?uid(r.boot):'—'],
      ['Last assembly duration',d?r.assembly_ms+' ms':'—'],
      ['Local transmitted packets / bytes',c?`${c.tx_packets} / ${c.tx_bytes}`:'—'],
      ['Local UART TX errors / abandoned batches',c?`${c.tx_errors} / ${c.tx_aborted}`:'—'],
      ['Local UART errors / dropped bytes',r?`${r.uart_errors} / ${r.uart_dropped}`:'—'],
      ['Host rejected remote records',v.remote_decoder_errors??0],
      ['RF RSSI / bit error rate','Not exposed by this protocol']]);
  }
  window.AtlasRemote={presentation,render};
})();
