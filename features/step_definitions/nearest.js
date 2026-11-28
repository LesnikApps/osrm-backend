// Step definitions for testing nearest point snapping API
import util from 'util';

import assert from 'node:assert';
import { When } from '@cucumber/cucumber';

When(/^I request nearest I should get$/, async function (table) {
  await this.reprocessAndLoadData();
  const testRow = function (row, _ri) {
    return new Promise((resolve, reject) => {
      const inNode = this.findNodeByName(row.in);
      if (!inNode) return reject(new Error(util.format('*** unknown in-node "%s"', row.in)));

      this.requestNearest(inNode, this.queryParams, (err, response, body) => {
        if (err) return reject(err);
        let coord;
        const headers = new Set(table.raw()[0]);

        const got = { in: row.in };

        if (body.length) {
          const json = JSON.parse(body);
          got.code = json.code;

          if (response.statusCode === 200) {

            if (headers.has('data_version')) {
              got.data_version = json.data_version || '';
            }

            if (json.waypoints && json.waypoints.length) {
              if (headers.has('result_count')) {
                got.result_count = json.waypoints.length.toString();
              }

              if (headers.has('name')) {
                got.name = json.waypoints[0].name || '';
              }

              if (headers.has('snapping_distance')) {
                const dist = json.waypoints[0].distance;
                got.snapping_distance = dist != null ? dist.toFixed(1) : '';
              }

              if (row.out) {
                coord = json.waypoints[0].location;

                got.out = row.out;

                const outNode = this.findNodeByName(row.out);
                if (!outNode) return reject(new Error(util.format('*** unknown out-node "%s"', row.out)));

                Object.keys(row).forEach((key) => {
                  if (key === 'out') {
                    if (this.FuzzyMatch.matchLocation(coord, outNode)) {
                      got[key] = row[key];
                    } else {
                      row[key] = util.format('%s [%d,%d]', row[key], outNode.lat, outNode.lon);
                    }
                  } else if (key === 'nodes') {
                    const nodeNames = row.nodes.split(',').map(n => n.trim()).filter(n => n.length > 0);
                    if (nodeNames.length !== 2)
                      throw new Error(util.format('*** nodes column must be "from,to", got "%s"', row.nodes));
                    const fromNode = this.findNodeByName(nodeNames[0]);
                    const toNode = this.findNodeByName(nodeNames[1]);
                    if (!fromNode) throw new Error(util.format('*** unknown from-node "%s"', nodeNames[0]));
                    if (!toNode) throw new Error(util.format('*** unknown to-node "%s"', nodeNames[1]));
                    const actualNodes = json.waypoints[0].nodes;
                    if (actualNodes && actualNodes[0] === fromNode.id && actualNodes[1] === toNode.id) {
                      got.nodes = row.nodes;
                    } else {
                      row.nodes = util.format('%s [got: %s,%s]', row.nodes,
                        actualNodes ? actualNodes[0] : '?', actualNodes ? actualNodes[1] : '?');
                    }
                  }
                });
              }
            }

          }
          resolve(got);
        }
        else {
          resolve();
        }
      });
    });
  }.bind(this);

  await this.processRowsAndDiff(table, testRow);
});

When(/^I request nearest for multiple coordinates I should get$/, async function (table) {
  await this.reprocessAndLoadData();
  const rows = table.hashes();

  const nodes = rows.map((row) => {
    const node = this.findNodeByName(row.in);
    if (!node) throw new Error(util.format('*** unknown in-node "%s"', row.in));
    return node;
  });

  const params = Object.assign({}, this.queryParams);
  if (rows.some((row) => row.radius)) {
    params.radiuses = rows.map((row) => (row.radius ? row.radius : '')).join(';');
  }

  const { res: response, body } = await new Promise((resolve, reject) => {
    this.requestNearestBatch(nodes, params, (err, response, body) => {
      if (err) return reject(err);
      resolve({ res: response, body });
    });
  });

  assert.strictEqual(response.statusCode, 200, `expected 200, got ${response.statusCode}: ${body}`);
  const json = JSON.parse(body);
  assert.strictEqual(json.code, 'Ok', `expected code Ok, got ${json.code}: ${body}`);
  assert.strictEqual(
    json.waypoints.length,
    rows.length,
    `expected ${rows.length} waypoint groups, got ${json.waypoints.length}`,
  );

  rows.forEach((row, i) => {
    const group = json.waypoints[i];

    if (row.out === 'NoSegment') {
      assert.ok(
        !Array.isArray(group) && group.code === 'NoSegment',
        `coordinate ${i} (${row.in}): expected NoSegment, got ${JSON.stringify(group)}`,
      );
      return;
    }

    assert.ok(
      Array.isArray(group) && group.length,
      `coordinate ${i} (${row.in}): expected matches, got ${JSON.stringify(group)}`,
    );

    const outNode = this.findNodeByName(row.out);
    if (!outNode) throw new Error(util.format('*** unknown out-node "%s"', row.out));

    const coord = group[0].location;
    assert.ok(
      this.FuzzyMatch.matchLocation(coord, outNode),
      util.format('coordinate %d (%s): expected near %s, got [%d,%d]', i, row.in, row.out, coord[0], coord[1]),
    );
  });
});
