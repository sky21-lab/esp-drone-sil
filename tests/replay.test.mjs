import assert from 'node:assert/strict';
import test from 'node:test';
import {sample, bounds} from '../python/esp_drone_sil/web/replay.js';

const series = {
  timeSec:[0,.001,.021], truePn:[0,1,3], truePe:[0,0,1],
  trueYawDeg:[178,179,-179], trueRollDeg:[-178,-179,179], navWpReached:[0,0,1]
};

test('sampling respects timestamps and wraps angles through the shortest turn',()=>{
  const frame = sample(series,.011);
  assert.ok(Math.abs(frame.truePn-2)<1e-12);
  assert.equal(frame.trueYawDeg,180);
  assert.equal(frame.trueRollDeg,-180);
  assert.equal(frame.navWpReached,0);
  assert.equal(sample(series,0).index,0);
  assert.equal(sample(series,.021).navWpReached,1);
});

test('overview includes both the flown path and unreached waypoints',()=>{
  assert.deepEqual(bounds({series,waypoints:[[200,150,100]]}),{north:100,east:75,size:200});
});
