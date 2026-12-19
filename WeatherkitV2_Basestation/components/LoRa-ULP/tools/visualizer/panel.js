"use strict";
const $ = id => document.getElementById(id);
const palette = {
    APP_DATA : "#52d8ee",
    HBH_ACK : "#ffcf75",
    JOIN_ACK : "#84baff",
    DIO : "#a5a3ff",
    DAO : "#ce93ec",
    DIS : "#ec97ba",
    LINK_PROBE : "#fc915f",
    JOIN_REQ : "#c6e875",
    ROUTE_ERROR : "#ff7b82"
};
const radio = {
    SLEEP : "#475861",
    STANDBY : "#cba96d",
    TX : "#ed926c",
    RX : "#68ceac",
    CAD : "#a99ee0"
};
const colors = {
    LINK_UP : "#57aa88",
    LINK_DOWN : "#ed7778",
    PROBING : "#dfae52"
};
const stamp = t => (t / 1e6).toFixed(6) + " s";
const NO_NODE = 65535;
const rank = n => n == null || n === NO_NODE ? "—" : n;
const unit = (n, suffix) => n == null ? "—" : n + " " + suffix;
const esc = s => String(s).replace(
    /[&<>"']/g, c => ({"&" : "&amp;", "<" : "&lt;", ">" : "&gt;", '"' : "&quot;", "'" : "&#39;"}[c]));
const label = e => e.action + (e.packet_type ? " · " + e.packet_type : "") + (e.state ? " · " + e.state : "");
const color = e => palette[e.packet_type] || "#9eafaf";
const packetEnd = e => e.end_us ?? e.t_us + e.airtime_us;
const packetHoldUs = 250000;
let cases = [], test, trace, events = [], idx = -1, time = 0, generation = 0, selectedNode = null;
let animation = 0;
let playing = false, last = 0, page = null, filtered = [], snapshots, states, powers, transmitted, received,
    packets = [], highlights = [], phase = [], cutoff = [], epochs = [], marks = [];
function upper(list, value, key) {
    let lo = 0, hi = list.length;
    while (lo < hi) {
        const m = (lo + hi) >>> 1;
        if (list[m][key] <= value)
            lo = m + 1;
        else
            hi = m;
    }
    return lo;
}
function latest(list) { return list[upper(list, idx, "index") - 1]; }
function nodeSignal(nodeId, snapshot) {
    const receptions = received.get(nodeId);
    return {
        power : latest(powers.get(nodeId))?.tx_power_dbm ?? snapshot?.tx_power_dbm,
        tx : latest(transmitted.get(nodeId))?.tx_power_dbm,
        rx : receptions[upper(receptions, time, "t_us") - 1]?.rssi
    };
}
function between(list, a, b) {
    return list.slice(Math.max(0, upper(list, a, "t_us") - 1), upper(list, b, "t_us"));
}
function legend(id, values) {
    $(id).innerHTML =
        Object.entries(values)
            .map(([ name, c ]) => '<span><i class="dot" style="background:' + c + '"></i>' + name + '</span>')
            .join("");
}
legend("legend", palette);
legend("radios", radio);
async function api(url, options) {
    const r = await fetch(url, options), data = await r.json();
    if (!r.ok)
        throw Error(data.error || r.statusText);
    return data;
}
function sidebar() {
    $("cases").replaceChildren();
    for (const c of cases.filter(c => $("category").selectedIndex === 0 ||
                                      c.category === $("category").value)) {
        const b = document.createElement("button");
        b.classList.toggle("active", c === test);
        b.title = c.name;
        b.innerHTML = '<span class="case-name">' + esc(c.name) + '</span> <small class="' +
                      (c.passed ? 'ok' : 'fail') + '">' +
                      (c.passed ? 'PASS' : 'FAIL') + '</small>';
        b.onclick = () => load(c);
        $("cases").append(b);
    }
}
async function suite(rerun) {
    $("rerun").disabled = true;
    stop();
    $("status").textContent = rerun ? "Building and running tests…" : "";
    try {
        const data = await api(rerun ? "/api/rerun" : "/api/summary", rerun ? {method : "POST"} : {});
        cases = data.tests;
        const passed = cases.filter(c => c.passed).length;
        $("counts").textContent = passed + " passed · " + (cases.length - passed) + " failed";
        $("category").replaceChildren(new Option("All categories"));
        for (const c of new Set(cases.map(t => t.category)))
            $("category").add(new Option(c));
        await load(cases.find(c => c.name === test?.name) || cases[0]);
        if (data.diagnostics)
            $("status").textContent = data.diagnostics;
    } catch (e) {
        $("status").textContent = e.message;
    } finally {
        $("rerun").disabled = false;
    }
}
async function load(c) {
    const token = ++generation;
    stop();
    try {
        const data = await api("/api/trace/" + encodeURIComponent(c.trace_file));
        if (token !== generation)
            return;
        test = c;
        trace = data;
        events = data.events;
        events.forEach((e, i) => e.index = i);
        snapshots = new Map();
        states = new Map();
        powers = new Map();
        transmitted = new Map();
        received = new Map();
        for (const n of trace.nodes) {
            snapshots.set(n.node_id, []);
            states.set(n.node_id, []);
            powers.set(n.node_id, []);
            transmitted.set(n.node_id, []);
            received.set(n.node_id, []);
        }
        for (const e of events) {
            if (e.action === "SNAPSHOT")
                snapshots.get(e.node_id)?.push(e);
            if (e.action === "RADIO")
                states.get(e.node_id)?.push(e);
            if (e.action === "RADIO_POWER")
                powers.get(e.node_id)?.push(e);
        }
        packets = events.filter(e => e.tx_node != null);
        for (const e of packets) {
            transmitted.get(e.tx_node)?.push(e);
            for (const delivery of e.rx_deliveries || []) {
                if (delivery.reason == null && delivery.rssi != null)
                    received.get(delivery.receiver_id)?.push({t_us : packetEnd(e), rssi : delivery.rssi});
            }
        }
        for (const samples of received.values())
            samples.sort((a, b) => a.t_us - b.t_us);
        highlights = events.filter(e => ["RELAY_FORWARD", "APP_RX_HANDLER_CALLED"].includes(e.action));
        phase = events.filter(e => e.action === "PHASE");
        cutoff = events.filter(e => e.action === "HARD_CUTOFF");
        epochs = events.filter(e => e.action === "1PPS");
        $("title").textContent = c.name;
        $("meta").textContent = c.category + " · " + c.duration_ms.toFixed(2) + " ms host time";
        $("filter").replaceChildren(new Option("All events", ""));
        for (const k of [...new Set(events.flatMap(e => [e.action, e.packet_type]).filter(Boolean))].sort())
            $("filter").add(new Option(k));
        $("scrub").max = trace.duration_us || Math.max(0, events.length - 1);
        $("scrub").setAttribute("aria-label",trace.duration_us ? "Replay time" : "Event index");
        const assertionEvents = events.filter(e => e.action === "ASSERTION");
        $("checks").replaceChildren(...c.assertions.map((a,i) => {
            const b = document.createElement("button");
            b.innerHTML = '<b class="' + (a.passed ? 'ok' : 'fail') + '">' + (a.passed ? 'PASS' : 'FAIL') +
                          '</b> ' + esc(a.message);
            b.title = "mesh_tests.cpp line " + a.line;
            b.onclick = () => jump(assertionEvents[i]);
            return b;
        }));
        const selectNode = $("node");
        selectNode.replaceChildren(...trace.nodes.map(n => new Option("Node " + n.node_id + " · " + n.role,
                                                                      n.node_id)));
        selectNode.disabled = !trace.nodes.length;
        if (selectNode.disabled)
            selectNode.add(new Option("No nodes", ""));
        if (!snapshots.get(selectedNode)?.length)
            selectedNode = (trace.nodes.find(n => snapshots.get(n.node_id).length && n.role !== "Gateway") ??
                            trace.nodes[0])?.node_id ?? null;
        selectNode.value = selectedNode ?? "";
        filtered = events;
        $("status").textContent = "";
        sidebar();
        seek(0,trace.duration_us ? null : 0);
    } catch (e) {
        if (token === generation)
            $("status").textContent = e.message;
    }
}
function seek(t, index = null) {
    if (!trace)
        return;
    time = Math.min(trace.duration_us, Math.max(0, t));
    idx = index ?? upper(events, time, "t_us") - 1;
    page = null;
    $("scrub").value = trace.duration_us ? time : idx;
    $("time").textContent = trace.duration_us ? stamp(time) : "Event " + (idx+1) + " / " + events.length;
    draw();
}
function jump(e) {
    if (!e)
        return;
    stop();
    seek(e.t_us, e.index);
}
function meshPositions(nodes) {
    const {width, height} = $("mesh").viewBox.baseVal;
    return new Map(nodes.map((n, i) => {
        if (n.position)
            return [n.node_id, {x : n.position.x * width / 100, y : n.position.y * height / 100}];
        if (nodes.length === 1)
            return [n.node_id, {x : width * .5, y : height * .5}];
        if (nodes.length === 2)
            return [n.node_id, {x : width * (nodes[0] === n ? .29 : .71), y : height * .5}];
        const angle = -Math.PI / 2 + 2 * Math.PI * i / nodes.length;
        return [n.node_id, {x : width * (.5 + .34 * Math.cos(angle)), y : height * (.5 + .32 * Math.sin(angle))}];
    }));
}
function inset(from, toward, distance) {
    const dx = toward.x - from.x, dy = toward.y - from.y;
    const length = Math.hypot(dx, dy);
    return {x : from.x + dx * distance / length, y : from.y + dy * distance / length};
}
function linkCurve(from, to, lane = 1) {
    const dx = to.x - from.x, dy = to.y - from.y, length = Math.hypot(dx, dy);
    const bend = lane * Math.min(length * .14, 38) / length;
    const control = {x : (from.x + to.x) / 2 - dy * bend, y : (from.y + to.y) / 2 + dx * bend};
    const start = inset(from, control, 28), end = inset(to, control, 28);
    return {start, control, end,
            path : 'M' + start.x + ' ' + start.y + 'Q' + control.x + ' ' + control.y + ' ' + end.x + ' ' + end.y};
}
function pointOnCurve({start, control, end}, progress) {
    const rest = 1 - progress;
    return {
        x : rest * rest * start.x + 2 * rest * progress * control.x + progress * progress * end.x,
        y : rest * rest * start.y + 2 * rest * progress * control.y + progress * progress * end.y
    };
}
function transmissionArrows(positions) {
    const links = new Map();
    for (const packet of between(packets, time - 1000000, time)) {
        const end = packetEnd(packet);
        if (packet.index > idx || time > end + packetHoldUs)
            continue;
        const deliveries = packet.rx_deliveries || [];
        const nextHop = packet.header.next_hop_id;
        const targets = nextHop === NO_NODE
            ? deliveries.filter(d => d.reason !== "OUT_OF_RANGE")
            : [deliveries.find(d => d.receiver_id === nextHop) ?? {receiver_id : nextHop}];
        // Keep the latest packet on each directional link so bursts don't stack arrows.
        for (const target of targets)
            links.set(packet.tx_node + ":" + target.receiver_id, {packet, target, end});
    }
    let out = "";
    for (const {packet, target, end} of links.values()) {
        const from = positions.get(packet.tx_node), to = positions.get(target.receiver_id);
        if (!from || !to || from === to)
            continue;
        const curve = linkCurve(from, to, -1.75), inFlight = time < end;
        const failure = !inFlight && target.reason;
        const tx = packet.tx_power_dbm ?? "—";
        const rx = inFlight ? "…" : failure ? "—" : target.rssi ?? "—";
        const readings = "TX " + tx + " · RX " + rx;
        const description = label(packet) + " · " + packet.tx_node + " → " + target.receiver_id +
                            " · " + readings + " dBm" + (failure ? " · " + failure : "");
        const packetColor = color(packet);
        out += '<g data-event="' + packet.index + '" data-tx="' + packet.tx_node + '" data-rx="' +
               target.receiver_id + '" tabindex="0" role="button" aria-label="' + esc(description) + '">' +
               '<path class="packet-link' + (failure ? ' failed' : '') + '" d="' + curve.path +
               '" stroke="' + packetColor + '" marker-end="url(#packet-arrow)"/>';
        if (inFlight) {
            const progress = (time - packet.t_us) / Math.max(1, end - packet.t_us);
            const point = pointOnCurve(curve, progress);
            out += '<circle cx="' + point.x + '" cy="' + point.y + '" r="5" fill="' + packetColor + '"/>';
        }
        if (packet.header.next_hop_id !== NO_NODE || target.receiver_id === selectedNode) {
            const caption = pointOnCurve(curve, .5);
            out += '<text class="packet-readings" x="' + caption.x + '" y="' + (caption.y - 9) +
                   '" text-anchor="middle" style="fill:' + packetColor + '">' + readings + '</text>';
        }
        out += '<title>' + esc(description) + '</title></g>';
    }
    return out;
}
function parentLabel(node, snapshot) {
    if (node.role === "Gateway")
        return "Gateway";
    if (!snapshot)
        return "No snapshot";
    return snapshot.preferred_parent === NO_NODE ? "No parent" : "Parent " + snapshot.preferred_parent;
}
function mesh() {
    const svg = $("mesh-overlay"), nodes = trace.nodes, pos = meshPositions(nodes);
    const current = new Map(nodes.map(n => [n.node_id, latest(snapshots.get(n.node_id))]));
    let out = "";
    if (!nodes.length)
        out += '<text x="480" y="240" text-anchor="middle">Unit test · see assertions below</text>';
    const selected = current.get(selectedNode);
    for (const link of selected?.neighbor_table || []) {
        const from = pos.get(selectedNode), to = pos.get(link.node_id);
        if (!to || from === to || link.node_id === selected.preferred_parent ||
            current.get(link.node_id)?.preferred_parent === selectedNode)
            continue;
        const metrics = (link.has_measurement === false ? "—" : link.rssi) + " / " +
                        unit(link.required_tx_pwr_dbm, "dBm");
        const dash = link.state === "LINK_DOWN" ? "7 5" : "3 5";
        out += '<path class="neighbor-link" d="' + linkCurve(from, to).path + '" stroke="' +
               colors[link.state] + '" stroke-dasharray="' + dash + '"><title>Node ' + selectedNode +
               ' to ' + link.node_id + ' · ' + metrics + '</title></path>';
    }
    for (const n of nodes) {
        const child = pos.get(n.node_id), parentId = current.get(n.node_id)?.preferred_parent;
        const parent = pos.get(parentId);
        if (parent && parent !== child) {
            out += '<path class="parent-link" data-child="' + n.node_id + '" data-parent="' +
                   parentId + '" d="' + linkCurve(child, parent).path +
                   '" marker-end="url(#parent-arrow)"><title>Node ' + n.node_id +
                   ' prefers node ' + parentId + '</title></path>';
        }
    }
    out += transmissionArrows(pos);
    for (const n of nodes) {
        const a = pos.get(n.node_id), s = current.get(n.node_id), r = latest(states.get(n.node_id))?.state || "—";
        const active = between(highlights, time - 300000, time)
                           .filter(e => e.index <= idx && time - e.t_us <= 300000 &&
                                        (e.node_id ?? e.tx_node) === n.node_id)
                           .pop();
        const called = active?.action === "APP_RX_HANDLER_CALLED";
        const nodeLabel = parentLabel(n, s), parent = pos.get(s?.preferred_parent);
        const captionY = n.role === "Gateway" || parent?.y > a.y + 35 ? -52 : 40;
        const status = called ? "IRxHandler" : active?.action === "RELAY_FORWARD" ? "RELAY_FORWARD" : r;
        const {power, tx, rx} = nodeSignal(n.node_id, s);
        const readings = "PWR " + (power ?? "—") + " · TX " + (tx ?? "—") + " · RX " + (rx ?? "—");
        out += '<g class="mesh-node" transform="translate(' + a.x + ' ' + a.y +
               ')" tabindex="0" role="button" data-node="' + n.node_id + '" aria-label="Inspect node ' +
               n.node_id + ' · ' + nodeLabel + '" aria-pressed="' + (selectedNode === n.node_id) +
               '"><circle r="21" stroke="' + (called ? '#fff' : radio[r] || '#93aaa5') + '" stroke-width="' +
               (selectedNode === n.node_id ? 4 : 2) + '"/><text class="node-number" y="6" text-anchor="middle">' +
               n.node_id + '</text><text class="node-caption" y="' + captionY + '" text-anchor="middle">' +
               nodeLabel + '</text><text class="node-readings" y="' + (captionY + 17) +
               '" text-anchor="middle">' + readings + '</text><title>Node ' + n.node_id +
               ' · Rank ' + rank(s?.rank) + ' · ' + status + ' · ' + readings + ' dBm</title></g>';
    }
    svg.innerHTML = out;
}
function timeline() {
    const canvas = $("lanes"), width = canvas.clientWidth, height = 76 + trace.nodes.length * 23 + 28;
    const scale = devicePixelRatio || 1;
    if (canvas.width !== Math.round(width * scale) || canvas.height !== Math.round(height * scale)) {
        canvas.width = Math.round(width * scale);
        canvas.height = Math.round(height * scale);
        canvas.style.height = height + "px";
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(scale, 0, 0, scale, 0, 0);
    ctx.clearRect(0, 0, width, height);
    const span = Math.min(+$("zoom").value || trace.duration_us, trace.duration_us) || 1;
    const start = Math.max(0, Math.min(trace.duration_us - span, time - span * .35)), end = start + span;
    const left = 63, x = t => left + (t - start) / span * (width - left - 4);
    canvas.range = {start, span, left};
    marks = [];
    ctx.font = "11px monospace";
    ctx.fillStyle = "#afc1c4";
    ctx.fillText("Phase", 1, 31);
    ctx.fillText("Events", 1, 54);
    trace.nodes.forEach((n, i) => ctx.fillText("Node " + n.node_id, 1, 82 + i * 23));
    ctx.save();
    ctx.beginPath();
    ctx.rect(left, 0, width - left, height);
    ctx.clip();
    for (const e of between(phase, start, end)) {
        const w = x(e.end_us) - x(e.t_us);
        ctx.fillStyle = {CAP : "#38574b", CFP : "#333f50"}[e.phase] || "#274963";
        ctx.fillRect(x(e.t_us), 17, w - 1, 20);
        ctx.fillStyle = "#dbe8e5";
        if (w > 26)
            ctx.fillText(e.phase + (e.slot >= 0 ? " " + e.slot : ""), x(e.t_us) + 2, 31);
        marks.push({x : x(e.t_us), y : 26, e});
    }
    for (const e of between(epochs, start, end)) {
        ctx.fillStyle = "#9bcab8";
        ctx.fillRect(x(e.t_us), 8, 1, height - 32);
        if (span <= 5000000)
            ctx.fillText("1PPS", x(e.t_us) + 2, 11);
        marks.push({x : x(e.t_us), y : 8, e});
    }
    trace.nodes.forEach((n, i) => {
        const lane = states.get(n.node_id), y = 70 + i * 23;
        for (const e of between(lane, start, end)) {
            const next = lane[upper(lane, e.index, "index")];
            ctx.fillStyle = radio[e.state];
            ctx.fillRect(x(e.t_us), y, Math.max(1, x(next?.t_us ?? end) - x(e.t_us)), 15);
            marks.push({x : x(e.t_us), y : y + 7, e});
        }
    });
    for (const e of between(cutoff, start, end)) {
        ctx.fillStyle = "#df827d";
        ctx.fillRect(x(e.t_us), 36, 1, 7);
        marks.push({x : x(e.t_us), y : 40, e});
    }
    for (const e of between(events, start, end)) {
        if ([ "RADIO", "PHASE", "SNAPSHOT", "HARD_CUTOFF", "1PPS" ].includes(e.action))
            continue;
        ctx.fillStyle = color(e);
        ctx.fillRect(x(e.t_us), 46, 3, 13);
        marks.push({x : x(e.t_us), y : 52, e});
    }
    ctx.fillStyle = "#fff";
    ctx.fillRect(x(time), 0, 1, height - 20);
    ctx.fillStyle = "#bacbc9";
    ctx.fillText(stamp(start), left, height - 3);
    ctx.textAlign = "right";
    ctx.fillText(stamp(end), width - 4, height - 3);
    ctx.restore();
}
function log() {
    const cursor = upper(filtered, idx, "index") - 1;
    const start = page ?? Math.max(0, cursor - 5);
    $("events").innerHTML =
        filtered.slice(start, start + 12)
            .map(e => '<button data-event="' + e.index + '" class="' + (idx === e.index ? 'active' : '') +
                      '">' + stamp(e.t_us) + ' &nbsp; ' + label(e) + ' ' + (e.node_id ?? e.tx_node ?? "") +
                      '</button>')
            .join("") ||
        "No matching events";
    $("older").disabled = start === 0;
    $("later").disabled = start + 12 >= filtered.length;
}
function nodeState() {
    const s = selectedNode == null ? undefined : latest(snapshots.get(selectedNode));
    $("node-status").textContent = s ? "Snapshot at " + stamp(s.t_us) :
        selectedNode == null ? "This test has no simulated nodes." : "No snapshot for this node at this point.";
    $("node-neighbors").hidden = !s;
    if (!s) {
        $("node-stats").replaceChildren();
        $("neighbors").replaceChildren();
        return;
    }
    const stats = s.NetworkStats || {};
    const sync = stats.synced ?? s.sync_locked;
    const {power, tx, rx} = nodeSignal(selectedNode, s);
    const values = {
        "Preferred parent" : s.preferred_parent === NO_NODE ? "None" : rank(s.preferred_parent),
        "Rank" : rank(s.rank),
        "PPS sync" : sync == null ? "—" : sync ? "Locked" : "Unlocked",
        "Radio state" : latest(states.get(selectedNode))?.state ?? "—",
        "Radio power setting" : unit(power, "dBm"),
        "Last TX power" : unit(tx, "dBm"),
        "Last RX RSSI" : unit(rx, "dBm"),
        "Queue drops" : stats.queue_drops ?? "—",
        "Reroutes" : stats.reroutes ?? "—",
        "Probes" : stats.probes ?? "—"
    };
    $("node-stats").innerHTML = Object.entries(values)
        .map(([name, value]) => "<div><dt>" + name + "</dt><dd>" + esc(value) + "</dd></div>").join("");
    const neighbors = s.neighbor_table || [];
    const headers = ["Peer", "Link state", "Advertised parent", "Advertised rank", "RSSI (dBm)", "SNR (dB)",
                     "Required TX (dBm)", "Feedback SNR (dB)", "Last seen (ms)", "Probe exponent", "Next probe (ms)"];
    $("neighbors").innerHTML = neighbors.length ? '<table aria-label="One-hop neighbor stats"><thead><tr>' +
        headers.map(h => '<th scope="col">' + h + '</th>').join("") + '</tr></thead><tbody>' +
        neighbors.map(n => '<tr>' + [
            n.node_id, n.state, rank(n.advertised_parent), rank(n.advertised_rank),
            n.has_measurement === false ? "—" : n.rssi, n.has_measurement === false ? "—" : n.snr,
            n.required_tx_pwr_dbm, n.has_feedback === false ? "—" : n.feedback_snr, n.last_seen_ms,
            n.probe_exponent, n.next_probe_ms || "—"
        ].map(value => "<td>" + esc(value ?? "—") + "</td>").join("") + '</tr>').join("") +
        "</tbody></table>" : "<p>No known neighbors.</p>";
}
function inspector() {
    const e = events[idx];
    if (!e) {
        $("inspect").textContent = "Select an event or assertion.";
        return;
    }
    const flags = [ "IS_ACK", "REQ_HBH_ACK", "REQ_E2E_ACK", "IS_NACK", "IS_PROBE", "SOURCE_ROUTED" ];
    const ascii = (e.payload_hex || "")
                      .match(/../g)
                      ?.map(b => {
                          const n = parseInt(b, 16);
                          return n >= 32 && n < 127 ? String.fromCharCode(n) : ".";
                      })
                      .join("") ||
                  "";
    $("inspect").innerHTML = '<b>' + label(e) + '</b><br>' +
                             flags.filter((_, i) => e.header?.flags & (1 << i))
                                 .map(f => '<span class="badge">' + f + '</span>')
                                 .join("") +
                             (e.header ? '<pre>ASCII  ' + esc(ascii) + '</pre>' : '') + '<pre>' +
                             esc(JSON.stringify(e, (k, v) => k === "index" ? undefined : v, 2)) + '</pre>';
}
function draw() {
    mesh();
    nodeState();
    timeline();
    log();
    inspector();
}
function stop() {
    cancelAnimationFrame(animation);
    playing = false;
    $("play").textContent = "Play";
}
function tick(now) {
    if (!playing)
        return;
    const speed = parseFloat($("speed").value);
    if (trace.duration_us) {
        seek(time + (now-last)*1000*speed);
        last = now;
        if (time >= trace.duration_us) return stop();
    } else if ((now-last)*speed >= 600) {
        const next = idx+1;
        if (next >= events.length) return stop();
        seek(0,next);
        last = now;
    }
    animation = requestAnimationFrame(tick);
}
$("play").onclick = () => {
    if (playing)
        return stop();
    if (!trace || !events.length)
        return;
    if (idx >= events.length-1) seek(0,trace.duration_us ? null : 0);
    playing = true;
    last = performance.now();
    $("play").textContent = "Pause";
    animation = requestAnimationFrame(tick);
};
$("scrub").oninput = e => {
    stop();
    if (trace?.duration_us) seek(+e.target.value);
    else if (trace) jump(events[+e.target.value]);
};
$("prev").onclick = () => jump(events[Math.max(0, idx - 1)]);
$("next").onclick = () => jump(events[Math.min(events.length - 1, idx + 1)]);
$("filter").onchange = e => {
    filtered = events.filter(v => !e.target.value || [ v.action, v.packet_type ].includes(e.target.value));
    page = null;
    log();
};
function paginate(delta) {
    page = Math.max(
        0, Math.min(filtered.length - 1, (page ?? Math.max(0, upper(filtered, idx, "index") - 6)) + delta));
    log();
}
$("older").onclick = () => paginate(-12);
$("later").onclick = () => paginate(12);
$("zoom").onchange = () => trace && timeline();
$("category").onchange = sidebar;
$("rerun").onclick = () => suite(true);
function chooseNode(id) {
    selectedNode = id;
    $("node").value = id;
    mesh();
    nodeState();
}
$("node").onchange = e => chooseNode(+e.target.value);
function select(e) {
    const item = e.target.closest("[data-event],[data-node]");
    if (!item)
        return;
    if (item.dataset.node != null) {
        chooseNode(+item.dataset.node);
        if (e.type === "keydown")
            $("mesh").querySelector('[data-node="' + selectedNode + '"]').focus();
    } else
        jump(events[+item.dataset.event]);
}
$("mesh").onclick = $("events").onclick = select;
$("mesh").onkeydown = e => {
    if (e.key === "Enter" || e.key === " ") {
        e.preventDefault();
        select(e);
    }
};
$("lanes").onclick = e => {
    if (!trace)
        return;
    const canvas = e.currentTarget, {start, span, left} = canvas.range;
    const x = e.offsetX, y = e.offsetY;
    const hit = marks.filter(m => Math.abs(m.y - y) <= 10 && Math.abs(m.x - x) < 9)
                    .sort((a, b) => Math.hypot(a.x - x, a.y - y) - Math.hypot(b.x - x, b.y - y))[0];
    if (hit)
        jump(hit.e);
    else {
        stop();
        seek(Math.round(start + (x - left) * span / (canvas.clientWidth - left - 4)));
    }
};
window.addEventListener("resize", () => trace && timeline());
suite(false);
