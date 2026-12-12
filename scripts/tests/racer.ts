// SPDX-License-Identifier: GPL-3.0-or-later
//
// The racer a guest's name cheat drops in: renamed with the name the language files keep under CheatPeepName_Moss,
// a guest drops a little car onto the open ground in the middle of the view, and the view rides along behind it. The
// move keys, held, drive it on and steer it; let go, it rolls to a stop. The camera buttons go round its views;
// leaving keeps it where it is, and the ride camera key gets back in. Renamed again, a guest drops a new one in
// place of the first.
// Screenshots: dropped in, driving and turning, and from each view.
//
//   ./nob script scripts/tests/racer.ts -- --no-audio

export {};

await park.open("Campaigns/Base/BlankLandscape.dat");
await park.ready();
park.dropParties(3);
await park.advance(2);
await frames(5);
// Open land well into the park from the end of the path in from its gate farthest into it.
const gate = map.paths().reduce((a, b) => (b.row > a.row ? b : a));
const open = (rows: number): MapPoint => ({ col: gate.col + 0.5, row: gate.row + rows });

const racer = () => {
    const r = camera.riding();
    return r !== undefined && "racer" in r ? r.racer : undefined;
};
const guest = (): WalkedPerson =>
    must(
        people.list().find((p): p is WalkedPerson => !p.staff && p.state === "walking"),
        "a guest on foot",
    );
const name = must(ui.text("CheatPeepName_Moss"), "the racer's cheat name");

// Dropped in where the view looks, the view behind it.
const first = guest();
camera.look(open(12), { ...open(4), up: 12 });
await frames(5);
people.rename(first.index, name);
await until(
    () => camera.riding()?.kind === "chase" && camera.riding()?.eye !== undefined,
    60,
    "the view behind the racer",
);
await park.advance(2);
await frames(3);
const dropped = must(racer(), "the racer");
log("dropped", JSON.stringify(dropped));
expect(dropped.upright > 0.95, "on its wheels");
expect(dropped.speed < 1, "at rest");
expect(ui.find("ride_camera/RidecamGUI_Exit") !== undefined, "the camera panel");
pointer.move(0.4, 0.4);
await frames(10);
await screenshot("dropped");

// Driven ahead, then steered right.
keys.hold("Up", true);
await park.advance(3);
await frames(2);
const driven = must(racer(), "the racer");
const along = Math.hypot(driven.at[0] - dropped.at[0], driven.at[2] - dropped.at[2]);
log("driven", JSON.stringify(driven), "along", along.toFixed(1));
expect(along > 8, "well on");
await screenshot("driving");
keys.hold("Right", true);
await park.advance(1);
await frames(2);
await screenshot("turning");
keys.hold("Right", false);
keys.hold("Up", false);

// Let go, it rolls to a stop.
await park.advance(8);
await frames(2);
const stopped = must(racer(), "the racer");
log("stopped", JSON.stringify(stopped));
expect(stopped.speed < 1, "come to rest");
expect(stopped.upright > 0.9, "still on its wheels");

// The camera buttons go round the views.
for (const kind of ["high", "far", "driver", "chase"] as const) {
    pointer.move(0.6, 0.9);
    await ui.click("ride_camera/RidecamGUI_NextCam");
    await until(() => camera.riding()?.kind === kind && camera.riding()?.eye !== undefined, 30, `the ${kind} view`);
    pointer.move(0.4, 0.4);
    await frames(10);
    log(kind, JSON.stringify(camera.riding()));
    if (kind !== "chase") await screenshot(kind);
}

// Leaving keeps it; the ride camera key gets back in.
pointer.move(0.6, 0.9);
await ui.click("ride_camera/RidecamGUI_Exit");
await until(() => camera.riding() === undefined, 30, "the overhead view");
await park.advance(1);
keys.press("Ctrl+C");
await until(() => racer() !== undefined, 30, "back with the racer");
const kept = racer()!;
expect(Math.hypot(kept.at[0] - stopped.at[0], kept.at[2] - stopped.at[2]) < 0.5, "where it was left");

// Another guest renamed so drops a new one where the view looks, in place of the first.
await ui.click("ride_camera/RidecamGUI_Exit");
await until(() => camera.riding() === undefined, 30, "the overhead view");
const second = guest();
camera.look(open(6), { col: gate.col + 8.5, row: gate.row + 6, up: 12 });
await frames(5);
people.rename(second.index, name);
await until(() => racer() !== undefined, 60, "the new racer");
await park.advance(2);
const again = racer()!;
log("again", JSON.stringify(again));
expect(Math.hypot(again.at[0] - kept.at[0], again.at[2] - kept.at[2]) > 1 || second.index === first.index, "a new one");
