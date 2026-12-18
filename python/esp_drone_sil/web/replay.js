// Sample by the simulator clock, including the shorter intervals at each end.
export function sample(series, time) {
  const times = series.timeSec;
  let left = 0, right = times.length - 1;
  while (right - left > 1) {
    const mid = (left + right) >> 1;
    if (times[mid] <= time) left = mid;
    else right = mid;
  }
  const fraction = Math.max(0, Math.min(1, (time-times[left])/(times[right]-times[left])));
  const frame = {index:fraction === 1 ? right : left};
  for (const [key, values] of Object.entries(series)) {
    let delta = values[right] - values[left];
    if (key.endsWith('Deg')) delta = (delta + 540) % 360 - 180;
    frame[key] = key === 'navWpReached' ? values[frame.index] : values[left] + fraction*delta;
  }
  return frame;
}

export function bounds(flight) {
  const s = flight.series;
  const east = [...s.truePe, ...flight.waypoints.map(w => w[1])];
  const north = [...s.truePn, ...flight.waypoints.map(w => w[0])];
  const west = Math.min(...east), south = Math.min(...north);
  const width = Math.max(...east) - west, height = Math.max(...north) - south;
  return {east:west+width/2, north:south+height/2, size:Math.max(width,height,80)};
}
