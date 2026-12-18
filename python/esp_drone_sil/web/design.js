const $ = id => document.getElementById(id);
const form = $('designForm');
const dialog = $('setup');
const control = name => form.elements.namedItem(name);
let schema, previousGains, comparison;

export async function request(url, settings) {
  const response = await fetch(url, settings ? {
    method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(settings)
  } : {});
  if (!response.headers.get('content-type')?.includes('application/json')) {
    throw Error('Check the local viewer server and reload.');
  }
  const data = await response.json();
  if (!response.ok) throw Error(data.error || 'Flight failed.');
  return data;
}

function status(message, error=false) {
  $('designStatus').textContent = message;
  $('designStatus').classList.toggle('error',error);
}

function buildInputs() {
  const runway = Object.entries(schema.runway);
  const groups = {condition:Object.entries(schema.condition),airframe:Object.entries(schema.airframe),
    takeoff:runway.slice(0,4),cruise:runway.slice(4,7),landing:runway.slice(7)};
  for (const [group,fields] of Object.entries(groups)) {
    $(group).innerHTML = fields.map(([key,[label,min,max,step]])=>
      `<label>${label}<input required type="number" name="${key}" min="${min}" max="${max}" step="any"
        data-increment="${step}" title="${min} to ${max}"></label>`
    ).join('');
  }
  const terms = ['Kp','Ki','Kd'];
  $('gains').innerHTML = '<span></span><span>Kp</span><span>Ki</span><span>Kd</span>' +
    Object.entries(schema.loops).map(([key,[label,...limits]])=>
      `<span>${label}</span>` + terms.map((term,i)=>
        `<input type="number" required name="${key+term}" aria-label="${label} ${term}"
                min="0" max="${limits[i]}" step="any">`
      ).join('')
    ).join('');
}

function read() {
  return Object.fromEntries(Object.keys(schema.defaults).map(key=>[key,control(key).valueAsNumber]));
}

function write(values) {
  for (const [key,value] of Object.entries(values)) control(key).value = value;
}

function runwayFlight() {
  return $('designMission').value === 'runway';
}

function chooseFlight() {
  const runway = runwayFlight();
  $('flightHeading').textContent = runway ? 'Runway flight' : 'Level flight';
  $('trimTitle').textContent = runway ? 'Phase trims' : 'Trim solution';
  $('runwaySettings').hidden = $('runwayNote').hidden = !runway;
  for (const name of ['speed','altitude']) control(name).parentElement.hidden = runway;
  for (const el of form.querySelectorAll('input')) {
    if (el.closest('[hidden]') && !el.validity.valid) el.value = schema.defaults[el.name];
  }
  showTrim(null);
  clearComparison();
}

function showTrim(t, points) {
  $('solution').classList.toggle('phases',!!points);
  if (!t) {
    $('solution').textContent = 'Recalculate trim for these settings.';
    return;
  }
  if (points) {
    const rows = [['Airspeed · m/s','speed'],['Climb · m/s','climb'],['Pitch · °','pitch'],
      ['Angle of attack · °','alpha'],['Elevator · °','elevator'],['Throttle · %','throttle']];
    const phases = ['Climb','Cruise','Approach'];
    $('solution').innerHTML = '<table><tbody><tr><th></th><th>Climb</th><th>Cruise</th><th>Approach</th></tr>'+
      rows.map(([label,key])=>'<tr><th>'+label+'</th>'+phases.map(name=>
        '<td>'+points[name][key].toFixed(2)+'</td>').join('')+'</tr>').join('')+'</tbody></table>';
    return;
  }
  const metrics = [
    ['Pitch',t.pitch,'°'],['Angle of attack',t.alpha,'°'],['Elevator',t.elevator,'°'],
    ['Throttle',t.throttle,'%'],['Dynamic pressure',t.pressure,' Pa'],['Wing loading',t.loading,' N/m²']
  ];
  $('solution').innerHTML = metrics.map(([label,value,unit])=>
    `<div>${label}<b>${value.toFixed(2)}${unit}</b></div>`).join('');
}

function plot() {
  const {before,after} = comparison;
  const key = $('metric').value;
  const target = {roll:15,pitch:2,speed:1}[key];
  const tau = control('response').valueAsNumber;
  const goal = before.time.map(t=>target*(1-Math.exp(-t/tau)));
  const low = Math.min(0,...before[key],...after[key]);
  const high = Math.max(target,...before[key],...after[key]);
  function line(values,color,dash='') {
    const points = values.map((value,i)=>
      (42+before.time[i]*61)+','+(100-87*(value-low)/(high-low))).join(' ');
    return `<polyline points="${points}" fill="none" stroke="${color}" stroke-width="2" stroke-dasharray="${dash}"/>`;
  }
  $('responsePlot').innerHTML = `
    <path d="M42 13H408M42 56H408M42 100H408" stroke="#385467"/>
    <g fill="#bfcedb" font-size="11">
      <text x="0" y="16">${high.toFixed(1)}</text><text x="0" y="104">${low.toFixed(1)}</text>
      <text x="40" y="119">0 s</text><text x="218" y="119">3 s</text><text x="392" y="119">6 s</text>
    </g>${line(goal,'#c6d6e5','5 4')}${line(before[key],'#ffb188')}${line(after[key],'#65f4dc')}`;
  $('score').textContent = 'Combined score  '+before.score.toFixed(3)+' → '+after.score.toFixed(3);
  $('comparison').hidden = false;
  $('comparison').scrollIntoView({block:'nearest'});
}

function clearComparison() {
  comparison = null;
  previousGains = null;
  $('undo').hidden = $('comparison').hidden = true;
  for (const input of form.querySelectorAll('.changed')) input.classList.remove('changed');
}

function busy(state) {
  for (const el of form.elements) el.disabled = state;
}

export function setupDesign(getFlight, pause, apply) {
  let resume;
  $('designMission').innerHTML = $('mission').innerHTML;
  $('designMission').onchange = chooseFlight;
  $('design').onclick = async () => {
    const flight = getFlight();
    if (!flight) return;
    resume = pause();
    $('designMission').value = flight.scenario;
    dialog.showModal();
    status('Loading settings…');
    busy(true);
    try {
      if (!schema) {
        schema = await request('/api/design');
        buildInputs();
      }
      chooseFlight();
      write(flight.settings);
      showTrim(flight.trim,flight.trims);
      $('setup').querySelector('.columns').scrollTop = 0;
      status('Changes apply to this tab when you fly.');
    } catch (error) {
      status(error.message,true);
    } finally {
      busy(false);
      if (!schema) $('apply').disabled = $('calculate').disabled = $('tune').disabled = $('reset').disabled = true;
    }
  };
  dialog.oncancel = event => { if ($('cancel').disabled) event.preventDefault(); };
  dialog.onclose = () => { if (resume) resume(); };
  $('cancel').onclick = () => dialog.close();
  form.onkeydown = event => {
    const el = event.target;
    if (!el.dataset.increment || !['ArrowUp','ArrowDown'].includes(event.key)) return;
    event.preventDefault();
    const next = Number(el.value) + (event.key==='ArrowUp' ? 1 : -1)*Number(el.dataset.increment);
    el.value = Number(Math.max(el.min,Math.min(el.max,next)).toFixed(7));
    el.dispatchEvent(new Event('input',{bubbles:true}));
  };
  form.oninput = event => {
    if (event.target === $('metric')) return;
    if (event.target.closest('.fields') && event.target.name !== 'response') showTrim(null);
    clearComparison();
    status('Draft changes');
  };
  $('metric').onchange = plot;
  $('reset').onclick = () => {
    write(schema.defaults);
    showTrim(null);
    clearComparison();
    status('Defaults restored in draft.');
  };
  $('undo').onclick = () => {
    write(previousGains);
    clearComparison();
    status('Previous PID gains restored.');
  };

  async function run(action) {
    if (!form.reportValidity()) return;
    const values = read();
    busy(true);
    status(action==='redesign' ? 'Testing PID gains…' : action==='trim' ? 'Checking equilibrium…' : 'Running flight…');
    try {
      if (action==='fly') {
        $('mission').value = $('designMission').value;
        await apply(values);
        resume = null;
        dialog.close();
        return;
      }
      const result = await request('/api/'+(runwayFlight()?'runway-':'')+action,values);
      showTrim(result.trim,result.trims);
      if (result.gains) {
        clearComparison();
        previousGains = {};
        for (const [key,value] of Object.entries(result.gains)) {
          previousGains[key] = values[key];
          control(key).classList.toggle('changed',value!==values[key]);
        }
        write(result.gains);
        comparison = result;
        $('undo').hidden = false;
        plot();
        status(result.before.score > result.after.score ? 'Lower score in the six-second step test.' : 'No lower score found. Gains unchanged.');
      } else {
        status(result.trims ? 'All three trims verified for 2 s each.' :
          'Trim verified · '+(result.trim.drift*1000).toFixed(2)+' mm altitude drift in 2 s');
        $('solution').scrollIntoView({block:'nearest'});
      }
    } catch (error) {
      status(error.message,true);
    } finally {
      busy(false);
    }
  }
  $('calculate').onclick = () => run('trim');
  $('tune').onclick = () => run('redesign');
  form.onsubmit = event => { event.preventDefault(); run('fly'); };
}
