// node tests/web/test_controller.js
const { test } = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const { join } = require("node:path");

function cockpit(t) {
    t.mock.timers.enable({ apis: ["Date", "setInterval", "setTimeout"], now: 10000 });
    const elements = new Map();
    function element(id) {
        if (!elements.has(id)) {
            elements.set(id, {
                style: {}, classList: { add() {}, remove() {}, toggle() {} },
                addEventListener(type, fn) { this[type] = fn; },
                setAttribute() {}, setPointerCapture() {},
                getBoundingClientRect() { return { top: 0, height: 100 }; }
            });
        }
        return elements.get(id);
    }
    const document = element("document");
    document.getElementById = element;
    document.querySelectorAll = () => [];
    document.currentScript = { dataset: { timeoutMs: "500" } };
    const commands = [];
    const window = element("window");
    const context = {
        window, document, Date, setTimeout, clearTimeout, setInterval, clearInterval,
        AbortController,
        fetch(url, options) {
            if (url.startsWith("/api/recording/")) {
                return Promise.resolve({ json: async () => ({}) });
            }
            const body = options.body && JSON.parse(options.body);
            commands.push([url, body]);
            if (window.offlineMode) return Promise.reject(new Error("lost connection"));
            if (window.slowHeartbeat && url === "/api/heartbeat") {
                return new Promise((resolve, reject) => {
                    options.signal.addEventListener("abort", () => reject(new Error("aborted")));
                });
            }
            const control_id = body && (body.throttle || body.steering) ? "held" : null;
            return Promise.resolve({ ok: true, json: async () => ({ status: "ok", control_id }) });
        }
    };
    vm.runInNewContext(fs.readFileSync(join(__dirname, "../../web_control/static/script.js"), "utf8"), context);
    async function tick(ms) {
        t.mock.timers.tick(ms);
        await new Promise(resolve => setImmediate(resolve));
    }
    return { tick, document, window, element, commands };
}

test("holding the slider renews the command, releasing it ends heartbeats", async t => {
    const { tick, element, commands } = cockpit(t);
    const slider = element("throttle-slider");
    slider.pointerdown({ pointerId: 1, clientY: 0, preventDefault() {} });
    await tick(50);
    await tick(200);
    assert.deepEqual(commands, [
        ["/api/control", { steering: 0, throttle: 0.11 }],
        ["/api/heartbeat", { control_id: "held" }]
    ]);
    slider.pointerup({ pointerId: 1 });
    await tick(50);
    await tick(1000);
    assert.equal(commands.length, 3);
    assert.equal(commands[2][1].throttle, 0);
});

test("releasing throttle preempts an unresponsive heartbeat", async t => {
    const { tick, document, window, commands } = cockpit(t);
    window.slowHeartbeat = true;
    document.keydown({ key: "w" });
    await tick(50);
    await tick(150);
    assert.equal(commands.at(-1)[0], "/api/heartbeat");
    document.keyup({ key: "w" });
    await tick(50);
    assert.deepEqual(commands.at(-1), ["/api/control", { steering: 0, throttle: 0 }]);
});

test("losing focus stops driving, including cruise", async t => {
    const { tick, element, window, commands } = cockpit(t);
    element("btn-cruise").click();
    await tick(1000);
    await tick(50);
    assert.equal(commands[0][1].throttle, 0.15);
    window.blur();
    await tick(50);
    await tick(2000);
    assert.deepEqual(commands.map(c => c[0]), ["/api/control", "/api/stop"]);
});

test("reconnecting never replays the previous throttle", async t => {
    const { tick, document, window, commands } = cockpit(t);
    document.keydown({ key: "w" });
    await tick(50);
    window.offlineMode = true;
    await tick(200);
    window.offlineMode = false;
    await tick(1000);
    document.keydown({ key: "a" });
    await tick(50);
    assert.deepEqual(commands.at(-1), ["/api/control", { steering: -0.5, throttle: 0 }]);
});
