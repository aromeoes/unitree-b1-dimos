// The Unitree B1 app: starts the B1 blueprint (simulation or the real robot), shows what it sees and maps, and drives
// it. Everything goes through DimOS topics in the run's zenoh domain (bus.js); nothing moves the robot without a key
// held or a button pressed here, and the drive publisher carries a deadman (the gateway publishes a stop if the page
// goes away while a key is held).
import { bus } from "./bus.js"
import { createMap, cloudXYZ } from "./map3d.js"

const $ = (id) => document.getElementById(id)
const appEl = $("app")

// -- settings -------------------------------------------------------------------------------------------------------
const DANCES = [
    ["wiggle", "Wiggle", 6, "Rolls the body side to side."],
    ["nod", "Nod", 4, "Nods the body forward and back."],
    ["look_around", "Look around", 8, "Turns the body slowly left and right, standing."],
    ["squat", "Squat", 6, "Bends the legs down and up."],
    ["circle", "Circle", 8, "Circles the body (roll and pitch together)."],
    ["twist", "Twist", 6, "Twists the body (yaw) with a quick roll."],
    ["spin", "Spin", 11, "Walks a full turn in place (needs 1.5 m clear all around)."],
    ["party", "Party", 20, "Wiggle, nod, twist, squat and circle in a row."],
]
const SETTINGS_KEY = "unitree-b1.settings"
// the computer that makes the B1's Wi-Fi: the relay runs there, and it reaches the robot's motion controller
const DEFAULT_HOST = "192.168.12.1"
const settings = Object.assign({ mode: "sim", host: DEFAULT_HOST, camera: "", speed: 0.5, agent: false },
    JSON.parse(localStorage.getItem(SETTINGS_KEY) || "{}"))
const saveSettings = () => localStorage.setItem(SETTINGS_KEY, JSON.stringify(settings))
const domainOf = (mode) => (mode === "sim" ? "b1-sim" : "b1-real")
function blueprintFor() {
    if (settings.mode === "sim") return settings.agent ? "unitree-b1.sim-agentic" : "unitree-b1.sim"
    return settings.agent ? "unitree-b1.real-agentic" : "unitree-b1.real"
}

let toastTimer = null
function toast(text, ms = 3200) {
    const t = $("toast"); t.textContent = text; t.hidden = false
    clearTimeout(toastTimer); toastTimer = setTimeout(() => { t.hidden = true }, ms)
}

// -- run control ----------------------------------------------------------------------------------------------------
const run = { state: "stopped", blueprint: null, other: null, output: "" }
const ours = (bp) => typeof bp === "string" && bp.startsWith("unitree-b1.")

async function pollActive() {
    try {
        const a = await fetch("../../gateways/dimos/active").then((r) => r.json())
        const launch = a.launch || {}
        const bp = a.blueprint || launch.blueprint || null
        let state = "stopped"
        if (a.running) state = "running"
        else if (launch.phase === "starting" || launch.phase === "launching" || launch.phase === "building") state = "starting"
        else if (launch.phase === "failed" && ours(launch.blueprint) && run.state !== "stopped") state = "failed"
        run.blueprint = bp
        run.other = (state === "running" || state === "starting") && !ours(bp) ? bp : null
        run.output = launch.output || ""
        if (state !== run.state) {
            if (state === "failed") toast("The run failed. Last lines: " + run.output.trim().split("\n").slice(-2).join(" | "), 9000)
            run.state = state
        }
    } catch (_) { /* Desktop restarting: keep the last state */ }
    renderRun()
}

function renderRun() {
    const mine = ours(run.blueprint) && run.state !== "stopped"
    const pill = $("run-pill"), text = $("run-text"), btn = $("run-btn")
    pill.dataset.state = run.other ? "stopped" : run.state
    if (run.other) { text.textContent = `Other run: ${run.other}`; btn.textContent = "Stop it" }
    else if (run.state === "running" && mine) { text.textContent = run.blueprint.replace("unitree-b1.", ""); btn.textContent = "Stop" }
    else if (run.state === "starting") { text.textContent = "Starting…"; btn.textContent = "Stop" }
    else if (run.state === "failed") { text.textContent = "Failed"; btn.textContent = "Start" }
    else if (external()) { text.textContent = "started elsewhere"; btn.textContent = "Start"; pill.dataset.state = "running" }
    else { text.textContent = "Not running"; btn.textContent = "Start" }
    btn.classList.toggle("pri", btn.textContent === "Start")
    btn.disabled = external() && !mine
    for (const b of [$("mode-sim"), $("mode-real")]) b.disabled = mine || run.state === "starting"
    // the domain to listen on: the running blueprint's, else the chosen mode's
    const domain = mine ? (run.blueprint.includes(".sim") ? "b1-sim" : "b1-real") : domainOf(settings.mode)
    if (domain !== bus.domain) { bus.setDomain(domain); resubscribe() }
    // the agent: known from our own launch; a run started elsewhere (a terminal) may have one, so the chat stays open
    const agentic = mine ? run.blueprint.endsWith("-agentic") : external()
    $("agent-off").hidden = agentic || !mine
    $("agent-sub").textContent = agentic ? "humancli" : "off"
}
/** The robot answers in this page's domain although this Desktop did not start it (dimos run from a terminal). */
function external() { return !mineRunning() && status != null && performance.now() - statusAt < 2500 }

$("run-btn").addEventListener("click", async () => {
    if (run.other) {
        if (!confirm(`DimOS is running ${run.other}. Stop it?`)) return
        return stopRun()
    }
    if (run.state === "running" || run.state === "starting") return stopRun()
    const domain = domainOf(settings.mode)
    const modules = { B1Connection: { max_speed: settings.speed } }
    if (settings.mode === "real") {
        modules.B1Connection.host = settings.host || DEFAULT_HOST
        if (settings.camera) modules.UrlCamera = { camera_url: settings.camera }
    }
    const body = { blueprint: blueprintFor(), config: { global: { viewer: "none", zenoh_domain: domain }, modules } }
    run.state = "starting"; renderRun()
    try {
        const r = await fetch("../../apps/@launcher/launch", { method: "POST", headers: { "content-type": "application/json" }, body: JSON.stringify(body) })
        if (!r.ok) throw new Error(`${r.status} ${await r.text()}`)
        toast(`Starting ${body.blueprint}`)
    } catch (e) {
        run.state = "failed"; renderRun(); toast(`Could not start: ${e.message}`, 8000)
    }
})

async function stopRun() {
    releaseAll()
    try {
        await fetch("../../gateways/dimos/active/stop", { method: "POST", headers: { "content-type": "application/json" }, body: "{}" })
        toast("Stopping")
    } catch (e) { toast(`Could not stop: ${e.message}`) }
    setTimeout(pollActive, 600)
}

// -- mode and settings ------------------------------------------------------------------------------------------------
function renderMode() {
    appEl.dataset.mode = settings.mode
    $("mode-sim").setAttribute("aria-pressed", String(settings.mode === "sim"))
    $("mode-real").setAttribute("aria-pressed", String(settings.mode === "real"))
    $("settings-sum").textContent = settings.mode === "sim" ? "MuJoCo lab" : settings.host || DEFAULT_HOST
    for (const el of document.querySelectorAll("[data-real]")) el.hidden = settings.mode !== "real"
    $("set-bp").textContent = `Blueprint: ${blueprintFor()}`
    $("rehearse").hidden = settings.mode !== "sim"
    renderBand()
    const max = Math.min(settings.speed, 1.0)
    $("spd").max = String(max)
    if (Number($("spd").value) > max) $("spd").value = String(max)
    $("spd").dispatchEvent(new Event("input"))
}
$("mode-sim").addEventListener("click", () => { settings.mode = "sim"; saveSettings(); renderMode(); renderRun() })
$("mode-real").addEventListener("click", () => {
    if (settings.mode !== "real" && !confirm("Real B1: the app will drive the real robot. Is the area around it clear, and is someone near it?")) return
    settings.mode = "real"; saveSettings(); renderMode(); renderRun()
})
$("settings-btn").addEventListener("click", (e) => {
    const m = $("settings"); if (!m.hidden) { m.hidden = true; return }
    const r = e.currentTarget.getBoundingClientRect()
    m.style.left = `${Math.min(r.left, innerWidth - 340)}px`; m.style.top = `${r.bottom + 6}px`
    $("set-host").value = settings.host; $("set-cam").value = settings.camera
    $("set-speed").value = settings.speed; $("set-agent").checked = settings.agent
    m.hidden = false
})
for (const id of ["set-host", "set-cam", "set-speed", "set-agent"]) {
    $(id).addEventListener("change", () => {
        settings.host = $("set-host").value.trim() || DEFAULT_HOST
        settings.camera = $("set-cam").value.trim()
        settings.speed = Math.max(0.1, Math.min(1.0, Number($("set-speed").value) || 0.5))
        settings.agent = $("set-agent").checked
        saveSettings(); renderMode()
    })
}
$("set-close").addEventListener("click", () => { $("settings").hidden = true })

// -- the robot's state ----------------------------------------------------------------------------------------------
let status = null, statusAt = 0, simState = null
let silentSince = null   // since when the relay has heard nothing from the robot
function renderBand() {
    const s = status && performance.now() - statusAt < 2500 ? status : null
    const monitor = !!(s && (s.flags || []).includes("MONITOR_ONLY"))
    appEl.dataset.estop = s && s.estopped ? "1" : "0"
    appEl.dataset.monitor = monitor ? "1" : "0"
    $("estop").textContent = s && s.estopped ? "RELEASE" : "E-STOP"
    if (s && s.estopped) { $("band-mode").textContent = "E-STOP"; $("band-text").textContent = "The robot holds still. Press RELEASE to drive again." }
    else if (monitor) { $("band-mode").textContent = "MONITOR ONLY"; $("band-text").textContent = "The relay only watches: the stock remote drives, DimOS cannot move the robot." }
    else if (settings.mode === "sim") { $("band-mode").textContent = "SIMULATION"; $("band-text").textContent = "MuJoCo lab: a simulated B1 with a Mid-360 lidar and its head camera" }
    else { $("band-mode").textContent = "REAL B1"; $("band-text").textContent = `The real robot, through the relay at ${settings.host || DEFAULT_HOST}` }
    const dot = $("link-dot")
    if (!s) { dot.className = "dot"; $("link-text").textContent = run.state === "running" ? "Waiting for the robot" : "No robot"; $("batt-text").textContent = ""; $("rtt-text").textContent = ""; return }
    // the relay answers but hears nothing from the robot (SDK 0 Hz): wrong SDK address, or the robot is off
    if (!(s.connected && s.relay && s.relay.sdk_hz === 0)) silentSince = null
    else if (silentSince == null) silentSince = performance.now()
    const silent = silentSince != null && performance.now() - silentSince > 2000
    dot.className = "dot " + (!s.connected ? "bad" : silent ? "warn" : "ok")
    $("link-text").textContent = !s.connected ? `No link to ${s.host}:${s.port}`
        : silent ? "Relay up, no data from the robot"
        : s.mode ? `B1 ${s.mode.replace(/_/g, " ")}` : "B1 connected"
    $("batt-text").textContent = s.soc != null ? `battery ${s.soc} %` : ""
    $("rtt-text").textContent = s.rtt_ms != null && s.connected ? `${s.rtt_ms.toFixed(0)} ms` : ""
}
setInterval(renderBand, 1000)

function kvRow(label, value, cls = "") { return `<div><span>${label}</span><span class="${cls}">${value}</span></div>` }
const f = (v, d = 2) => (v == null || Number.isNaN(v) ? "–" : Number(v).toFixed(d))
function renderRobot() {
    const s = status
    if (!s) { $("kv").innerHTML = kvRow("Robot", "no status yet"); return }
    const temps = s.motor_temp || []
    let hot = -1, hotI = 0
    temps.forEach((t, i) => { if (t > hot) { hot = t; hotI = i } })
    const legNames = ["FR hip", "FR thigh", "FR calf", "FL hip", "FL thigh", "FL calf", "RR hip", "RR thigh", "RR calf", "RL hip", "RL thigh", "RL calf"]
    const v = s.velocity || []
    const rows = [
        kvRow("Link", s.connected ? `${s.host}:${s.port}` : "no link", s.connected ? "" : "bad"),
        kvRow("Round trip", s.rtt_ms != null ? `${f(s.rtt_ms, 1)} ms` : "–"),
        kvRow("Relay", s.relay ? `SDK ${s.relay.sdk_hz} Hz · commands ${s.relay.cmd_hz} Hz · timeouts ${s.relay.timeouts}` : "–", s.relay && s.relay.timeouts ? "warn" : ""),
        kvRow("Who drives", s.has_control ? "DimOS (this app)" : (s.flags || []).includes("MONITOR_ONLY") ? "the stock remote (monitor only)" : "nobody yet"),
        kvRow("Mode", `${(s.mode || "–").replace(/_/g, " ")}${s.lying ? " · lying down" : ""}`),
        kvRow("Velocity", `${f(v[0])} m/s fwd · ${f(v[1])} side · ${f(v[2])} rad/s`),
        kvRow("Body height", s.body_height != null ? `${f(s.body_height)} m` : "–"),
        kvRow("Tilt", s.rpy ? `roll ${f(s.rpy[0] * 57.3, 0)}° · pitch ${f(s.rpy[1] * 57.3, 0)}°` : "–"),
        kvRow("Battery", s.soc != null ? `${s.soc} % · ${f((s.current_ma || 0) / 1000, 1)} A` : "–", s.soc != null && s.soc < 15 ? "bad" : s.soc < 30 ? "warn" : ""),
        kvRow("Cells", s.cell_mv ? `${f(s.cell_mv[0] / 1000, 2)} to ${f(s.cell_mv[1] / 1000, 2)} V` : "–", s.cell_mv && s.cell_mv[1] - s.cell_mv[0] > 150 ? "warn" : ""),
        kvRow("Battery temp", s.bms_temp != null ? `${s.bms_temp} °C` : "–", s.bms_temp > 55 ? "bad" : s.bms_temp > 45 ? "warn" : ""),
        kvRow("Hottest motor", hot >= 0 ? `${hot} °C (${legNames[hotI]})` : "–", hot > 75 ? "bad" : hot > 60 ? "warn" : ""),
        kvRow("Sent", s.sent ? `${s.sent.mode} · ${f(s.sent.vx)} ${f(s.sent.vy)} ${f(s.sent.wz)}` : "–"),
        kvRow("Speed limit", `${f(s.max_speed)} m/s · ${f(s.max_yaw_speed)} rad/s`),
        kvRow("Flags", (s.flags || []).join(" ") || "–"),
    ]
    $("kv").innerHTML = rows.join("")
    $("events").textContent = (s.events || []).slice(-8).reverse().join("\n")
}

// -- subscriptions ----------------------------------------------------------------------------------------------------
let subs = []
const map = createMap($("map-box"), { onGoal: sendGoal })
let mapAt = 0, lidarAt = 0, camFrames = [], detections = { objects: [] }, follow = { state: "idle" }, goal = null

function resubscribe() {
    for (const off of subs) { try { off() } catch (_) { /* gone */ } }
    subs = []
    status = null; simState = null
    subs.push(bus.subscribe("b1_status", (m) => {
        try { status = JSON.parse(m.data); statusAt = performance.now() } catch (_) { return }
        renderBand(); if (tab === "robot") renderRobot(); renderRemoteLive(); renderDances()
        if (recording) recording.samples.push(sampleOf(status))
    }, { type: "std_msgs.String" }))
    subs.push(bus.subscribe("sim_state", (m) => { try { simState = JSON.parse(m.data) } catch (_) { return } renderSim() }, { type: "std_msgs.String" }))
    subs.push(bus.subscribe("color_image_jpeg", drawJpeg, { type: "sensor_msgs.CompressedImage", maxHz: 15 }))
    subs.push(bus.subscribe("b1_detections", (m) => { try { detections = JSON.parse(m.data) } catch (_) { return } renderObjects(); drawBoxes() }, { type: "std_msgs.String" }))
    subs.push(bus.subscribe("b1_follow", (m) => { try { follow = JSON.parse(m.data) } catch (_) { return } renderFollow() }, { type: "std_msgs.String" }))
    subs.push(bus.subscribe("global_map", (m) => { map.setMap(cloudXYZ(m)); mapAt = performance.now(); renderMapSub() }, { type: "sensor_msgs.PointCloud2", maxHz: 2 }))
    subs.push(bus.subscribe("lidar", (m) => { map.setLidar(cloudXYZ(m, 2)); lidarAt = performance.now() }, { type: "sensor_msgs.PointCloud2", maxHz: 5 }))
    subs.push(bus.subscribe("odom", (m) => { if (m.pose) map.setPose(m.pose.position, m.pose.orientation) }, { type: "geometry_msgs.PoseStamped", maxHz: 30 }))
    subs.push(bus.subscribe("joint_state", (m) => { if (m.name) map.setJoints(m.name, m.position) }, { type: "sensor_msgs.JointState", maxHz: 20 }))
    subs.push(bus.subscribe("path", onPath, { type: "nav_msgs.Path" }))
    subs.push(bus.subscribe("goal_reached", (m) => { if (m.data && goal) { goal = null; map.setGoal(null); $("cancel-goal").hidden = true; toast("Arrived") } }, { type: "std_msgs.Bool" }))
    subs.push(bus.subscribe("b1_chat", onChat, { type: "std_msgs.String", delivery: "reliable" }))
    bus.prepare([["b1_command", "std_msgs.String"], ["stop_movement", "std_msgs.Bool"], ["goal_request", "geometry_msgs.PoseStamped"],
        ["b1_say", "std_msgs.String"], ...(bus.domain === "b1-sim" ? [["sim_command", "std_msgs.String"]] : [])]).catch(() => {})
    drivePub().catch(() => {})   // declared now, silent until a key is held
}

// -- camera -----------------------------------------------------------------------------------------------------------
let jpegBusy = false
function drawJpeg(msg) {
    camFrames.push(performance.now())
    if (jpegBusy || !msg.data || !window.createImageBitmap) return
    jpegBusy = true
    createImageBitmap(new Blob([msg.data], { type: "image/" + (msg.format || "jpeg") })).then((bm) => {
        const cv = $("cam-cv")
        if (cv.width !== bm.width || cv.height !== bm.height) { cv.width = bm.width; cv.height = bm.height; $("cam-ov").width = bm.width; $("cam-ov").height = bm.height }
        cv.getContext("2d").drawImage(bm, 0, 0); if (bm.close) bm.close()
        $("cam-hint").hidden = true
    }).catch(() => {}).then(() => { jpegBusy = false })
}
setInterval(() => {
    const now = performance.now()
    camFrames = camFrames.filter((t) => now - t < 2000)
    $("cam-sub").textContent = camFrames.length ? `head camera · ${(camFrames.length / 2).toFixed(0)} fps` : "head camera"
    if (!camFrames.length) $("cam-hint").hidden = false
    $("cam-hint").textContent = run.state === "running" ? (settings.mode === "real" && !settings.camera ? "No camera URL set (Robot settings)" : "Waiting for pictures") : "Start the robot to see its camera"
    renderMapSub()
}, 1000)
function colourOf(o, i) { return o.rgb ? `rgb(${o.rgb.join(",")})` : ["#1B3AFF", "#22903A", "#A26C21", "#7E9AFF"][i % 4] }
function drawBoxes() {
    const ov = $("cam-ov"), ctx = ov.getContext("2d")
    ctx.clearRect(0, 0, ov.width, ov.height)
    if (!$("cam-boxes").checked) return
    const W = ov.width, H = ov.height
    const px = Math.round(W / 34)   // the label stays readable when the picture is drawn small
    ctx.lineWidth = 2; ctx.font = `600 ${px}px -apple-system, Inter, sans-serif`; ctx.textBaseline = "top"
    for (const o of detections.objects || []) {
        if (o.missed) continue
        const [x1, y1, x2, y2] = o.box
        const isTarget = follow && follow.target === o.id && follow.state !== "idle"
        ctx.strokeStyle = isTarget ? "#F5C400" : o.label === "person" ? "#7E9AFF" : "rgba(255,255,255,.75)"
        ctx.lineWidth = isTarget ? 5 : 3
        ctx.strokeRect(x1 * W, y1 * H, (x2 - x1) * W, (y2 - y1) * H)
        const text = `${o.label} #${o.id} ${(o.conf * 100).toFixed(0)}%`
        const tw = ctx.measureText(text).width + 8
        const lh = px + 6, ty = Math.max(0, y1 * H - lh)
        ctx.fillStyle = ctx.strokeStyle; ctx.fillRect(x1 * W, ty, tw, lh)
        ctx.fillStyle = "#070707"; ctx.fillText(text, x1 * W + 4, ty + 3)
    }
}
$("cam-boxes").addEventListener("change", drawBoxes)
$("cam-ov").addEventListener("click", (e) => {
    const r = e.currentTarget.getBoundingClientRect(), x = (e.clientX - r.left) / r.width, y = (e.clientY - r.top) / r.height
    const hit = (detections.objects || []).find((o) => o.label === "person" && !o.missed && x >= o.box[0] && x <= o.box[2] && y >= o.box[1] && y <= o.box[3])
    if (hit) followTarget(hit.id)
})

// -- the map ----------------------------------------------------------------------------------------------------------
function renderMapSub() {
    const st = map.stats(), now = performance.now()
    const live = now - mapAt < 3000, lidarLive = now - lidarAt < 3000
    $("map-sub").textContent = live ? `${st.map.toLocaleString()} points · lidar ${lidarLive ? st.lidar.toLocaleString() : "–"}` : lidarLive ? "lidar only" : run.blueprint && run.blueprint.startsWith("unitree-b1.real") && isRunning() ? "no lidar on this B1: robot pose only, no map" : "waiting for the map"
    $("map-hint").hidden = !(run.state === "running" && !live && !lidarLive && settings.mode === "real")
}
for (const cb of document.querySelectorAll("[data-show]")) cb.addEventListener("change", () => map.show(cb.dataset.show, cb.checked))
$("follow-cam").addEventListener("click", (e) => { const on = e.currentTarget.getAttribute("aria-pressed") !== "true"; e.currentTarget.setAttribute("aria-pressed", String(on)); map.setFollow(on) })
$("reset-view").addEventListener("click", () => map.resetView())
$("go-btn").addEventListener("click", (e) => { const on = e.currentTarget.getAttribute("aria-pressed") !== "true"; e.currentTarget.setAttribute("aria-pressed", String(on)); map.setGoMode(on); if (on) toast("Click the floor where the robot should go") })
async function sendGoal(x, y, yaw) {
    if (!isRunning()) return toast("Start the robot first")
    goal = [x, y]; pathSeen = false; map.setGoal(goal); $("cancel-goal").hidden = false
    $("go-btn").setAttribute("aria-pressed", "false"); map.setGoMode(false)
    const q = { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) }
    await bus.send("goal_request", "geometry_msgs.PoseStamped", { header: { frame_id: "world", stamp: stampNow() }, pose: { position: { x, y, z: 0 }, orientation: q } })
    toast(`Going to (${x.toFixed(1)}, ${y.toFixed(1)})`)
}
// the planner clears the path when it gives up on a goal (and says goal_reached only on arrival)
let pathSeen = false, emptyTimer = null
function onPath(m) {
    const pts = (m.poses || []).map((p) => [p.pose.position.x, p.pose.position.y])
    map.setPath(pts)
    if (pts.length) { pathSeen = true; clearTimeout(emptyTimer); return }
    if (!goal) return
    clearTimeout(emptyTimer)
    emptyTimer = setTimeout(() => {
        if (!goal) return
        goal = null; map.setGoal(null); $("cancel-goal").hidden = true
        toast(pathSeen ? "Stopped before the goal (blocked or cancelled)" : "No way to get there. Pick free, mapped floor. Someone who walked by stays on the map as an obstacle until the next Start.", 5000)
    }, 600)
}
function stampNow() { const t = Date.now() / 1000; return { sec: Math.floor(t), nsec: Math.floor((t % 1) * 1e9) } }
$("cancel-goal").addEventListener("click", cancelGoal)
async function cancelGoal() {
    goal = null; map.setGoal(null); map.setPath([]); $("cancel-goal").hidden = true
    await bus.send("stop_movement", "std_msgs.Bool", { data: true })
}

// -- commands ---------------------------------------------------------------------------------------------------------
const mineRunning = () => run.state === "running" && ours(run.blueprint)
const isRunning = () => mineRunning() || external()
async function command(action, extra = {}) {
    await bus.send("b1_command", "std_msgs.String", { data: JSON.stringify({ action, ...extra }) })
}

// E-STOP: always sent, running or not (Esc too)
async function estop() {
    releaseAll()
    if (status && status.estopped) { await command("release"); toast("Released: the robot can move again"); return }
    // three times: it is idempotent, and one lost message must not leave the robot walking
    for (const wait of [0, 120, 250]) {
        if (wait) await new Promise((r) => setTimeout(r, wait))
        await Promise.allSettled([command("estop"), bus.send("stop_movement", "std_msgs.Bool", { data: true })])
    }
    goal = null; map.setGoal(null)
    toast("E-STOP sent: the robot holds still")
}
$("estop").addEventListener("click", estop)

for (const b of document.querySelectorAll("[data-act]")) {
    b.addEventListener("click", async () => {
        if (!isRunning()) return toast("Start the robot first")
        const act = b.dataset.act
        if (act === "damping" && !confirm("Damping: the motors go soft and the robot sinks to the ground. Do it?")) return
        await command(act)
        toast({ stand_up: "Standing up", lie_down: "Lying down", recovery: "Recovery stand", damping: "Damping" }[act])
    })
}
const bp = { pitch: $("bp-pitch"), roll: $("bp-roll"), yaw: $("bp-yaw"), h: $("bp-h") }
let poseTimer = null
for (const [k, el] of Object.entries(bp)) {
    el.addEventListener("input", () => {
        $(`bp-${k}-o`).textContent = k === "h" ? `${Math.round(Number(el.value) * 100)} cm` : `${el.value}°`
        if (!isRunning()) return
        clearTimeout(poseTimer); poseTimer = setTimeout(sendPose, 80)
    })
}
function sendPose() {
    const rad = (el) => (Number(el.value) * Math.PI) / 180
    command("pose", { roll: rad(bp.roll), pitch: -rad(bp.pitch), yaw: rad(bp.yaw), height: Number(bp.h.value) })
}
$("bp-zero").addEventListener("click", () => { for (const [k, el] of Object.entries(bp)) { el.value = "0"; el.dispatchEvent(new Event("input")) } })

// -- dances -----------------------------------------------------------------------------------------------------------
$("dances").innerHTML = DANCES.map(([name, title, secs, desc]) =>
    `<div class="dance" data-dance="${name}"><h4>${title}<small>${secs} s</small></h4><p>${desc}</p><button class="btn sm">Start</button><div class="bar"></div></div>`).join("")
for (const card of document.querySelectorAll("[data-dance]")) {
    card.querySelector("button").addEventListener("click", async () => {
        if (!isRunning()) return toast("Start the robot first")
        const name = card.dataset.dance
        if (status && status.dance === name) { await command("stop_dance"); return }
        if (status && status.lying) return toast("The robot is lying down: Stand up first")
        await command("dance", { name })
    })
}
function renderDances() {
    const s = status || {}
    for (const card of document.querySelectorAll("[data-dance]")) {
        const on = s.dance === card.dataset.dance
        card.classList.toggle("on", on)
        card.querySelector("button").textContent = on ? "Stop" : "Start"
        card.querySelector(".bar").style.width = on ? `${Math.round((s.dance_progress || 0) * 100)}%` : "0"
    }
    if (tab === "dances") $("tab-sub").textContent = s.dance ? `dancing: ${s.dance.replace("_", " ")}` : ""
}

// -- tabs ---------------------------------------------------------------------------------------------------------------
let tab = "dances"
for (const b of document.querySelectorAll("[data-tab]")) {
    b.addEventListener("click", () => {
        tab = b.dataset.tab
        for (const o of document.querySelectorAll("[data-tab]")) o.setAttribute("aria-selected", String(o === b))
        for (const p of document.querySelectorAll("[data-pane]")) p.hidden = p.dataset.pane !== tab
        $("tab-sub").textContent = ""
        if (tab === "robot") renderRobot()
    })
}

// -- keyboard drive -----------------------------------------------------------------------------------------------------
const ZERO = { linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } }
const KEYS = { KeyW: "w", KeyA: "a", KeyS: "s", KeyD: "d", KeyQ: "q", KeyE: "e" }
const held = new Set()
let drive = null, driveTimer = null, driveDomain = null
$("spd").addEventListener("input", () => { $("spd-o").textContent = `${Number($("spd").value).toFixed(2)} m/s` })
$("trn").addEventListener("input", () => { $("trn-o").textContent = `${Number($("trn").value).toFixed(2)} rad/s` })

function twist() {
    const k = (c) => (held.has(c) ? 1 : 0)
    const v = Number($("spd").value), w = Number($("trn").value)
    return { linear: { x: (k("w") - k("s")) * v, y: (k("q") - k("e")) * Math.min(v, 0.25), z: 0 }, angular: { x: 0, y: 0, z: (k("a") - k("d")) * w } }
}
async function drivePub() {
    if (!drive || driveDomain !== bus.domain) {
        if (drive) drive.close()
        driveDomain = bus.domain
        drive = await bus.publisher("tele_cmd_vel", "geometry_msgs.Twist", ZERO)
    }
    return drive
}
function renderKeys() {
    for (const el of document.querySelectorAll(".key[data-k]")) el.classList.toggle("on", held.has(el.dataset.k))
    const o = $("owner")
    o.className = "owner" + (held.size ? " on" : "")
    if (held.size) { const t = twist(); $("owner-text").textContent = `Driving: ${t.linear.x.toFixed(2)} m/s forward, ${t.linear.y.toFixed(2)} sideways, ${t.angular.z.toFixed(2)} rad/s turn` }
    else $("owner-text").textContent = "Hold W A S D (or Q E) to walk. Let go and it stops."
}
async function tick() {
    if (!held.size) return
    const pub = await drivePub()
    const r = pub.put(twist())
    if (r === "tripped") { held.clear(); stopDrive(); toast("The link hiccuped and the drive stopped. Press the key again.") }
    else if (r === false) { held.clear(); stopDrive(); toast(`Drive failed: ${pub.status.error}`) }
}
function press(k) {
    if (k === " ") { releaseAll(); return }
    if (!isRunning()) { toast("Start the robot first"); return }
    if (status && status.estopped) { toast("E-STOP is on: press RELEASE first"); return }
    if (status && status.lying) { toast("The robot is lying down: press Stand up first"); return }
    if (held.has(k)) return
    if (status && status.dance) command("stop_dance")
    held.add(k); renderKeys()
    if (!driveTimer) driveTimer = setInterval(tick, 50)
    tick()
}
function release(k) { if (!held.delete(k)) return; renderKeys(); if (!held.size) stopDrive() }
function stopDrive() {
    clearInterval(driveTimer); driveTimer = null
    if (drive) drive.stop()
    renderKeys()
}
function releaseAll() { held.clear(); stopDrive() }
const typing = (e) => /^(INPUT|TEXTAREA|SELECT)$/.test(e.target.tagName) && e.target.type !== "range" && e.target.type !== "checkbox"
document.addEventListener("keydown", (e) => {
    if (e.code === "Escape") { e.preventDefault(); estop(); return }
    if (typing(e) || e.metaKey || e.ctrlKey || e.altKey) return
    if (e.code === "Space") { e.preventDefault(); releaseAll(); return }
    const k = KEYS[e.code]; if (!k) return
    e.preventDefault(); if (!e.repeat) press(k)
})
document.addEventListener("keyup", (e) => { const k = KEYS[e.code]; if (k) release(k) })
window.addEventListener("blur", releaseAll)
document.addEventListener("visibilitychange", () => { if (document.hidden) releaseAll() })
for (const el of document.querySelectorAll(".key[data-k]")) {
    const k = el.dataset.k
    el.addEventListener("pointerdown", (e) => { e.preventDefault(); el.setPointerCapture(e.pointerId); press(k) })
    for (const ev of ["pointerup", "pointercancel", "lostpointercapture"]) el.addEventListener(ev, () => release(k))
}

// -- perception and follow ----------------------------------------------------------------------------------------------
function renderObjects() {
    const objs = (detections.objects || []).filter((o) => !o.missed)
    $("objs-empty").hidden = objs.length > 0
    $("perc-sub").textContent = detections.infer_ms != null ? `YOLO · ${objs.length} things · ${detections.infer_ms} ms` : "YOLO"
    $("objs").innerHTML = objs.map((o, i) => {
        const target = follow && follow.target === o.id && follow.state !== "idle"
        return `<li class="${target ? "target" : ""}"><span class="sw" style="background:${colourOf(o, i)}"></span><span>${o.label} <small>#${o.id}</small></span><small>${(o.conf * 100).toFixed(0)} %</small>${o.label === "person" ? `<button class="btn sm" data-follow="${o.id}">${target ? "Following" : "Follow"}</button>` : "<span></span>"}</li>`
    }).join("")
    for (const b of document.querySelectorAll("[data-follow]")) b.addEventListener("click", () => followTarget(Number(b.dataset.follow)))
}
function renderFollow() {
    const el = $("follow"), st = follow.state || "idle"
    el.dataset.state = st
    const who = follow.target != null ? `person #${follow.target}` : follow.description || "a person"
    $("follow-text").textContent = { idle: "Not following", following: `Following ${who}`, searching: `Looking for ${who}`, lost: `Lost ${who}` }[st] || st
    $("follow-btn").textContent = st === "idle" ? "Follow a person" : "Stop following"
}
async function followTarget(id) {
    if (!isRunning()) return toast("Start the robot first")
    await command("follow", { target: id })
    toast(`Following person #${id}. Any drive key takes over.`)
}
$("follow-btn").addEventListener("click", async () => {
    if (!isRunning()) return toast("Start the robot first")
    if ((follow.state || "idle") !== "idle") { await command("stop_follow"); return }
    await command("follow", { description: "" })
})

// -- agent chat ---------------------------------------------------------------------------------------------------------
const pendingSaid = []
function addMsg(role, text) {
    $("chat-empty").hidden = true
    const el = document.createElement("div"); el.className = `msg ${role}`; el.textContent = text
    const chat = $("chat"), atEnd = chat.scrollHeight - chat.scrollTop - chat.clientHeight < 40
    chat.appendChild(el)
    if (atEnd) chat.scrollTop = chat.scrollHeight
}
function onChat(m) {
    let e; try { e = JSON.parse(m.data) } catch (_) { return }
    if (e.role === "state") { $("aline").dataset.state = e.text; $("aline-text").textContent = e.text === "thinking" ? "Thinking…" : "Idle"; return }
    if (e.role === "you") { const i = pendingSaid.indexOf(e.text); if (i >= 0) { pendingSaid.splice(i, 1); return } }
    addMsg(e.role, e.text)
}
async function say(text) {
    text = text.trim(); if (!text) return
    if (!isRunning() || (mineRunning() && !run.blueprint.endsWith("-agentic"))) return toast("The agent is off: turn it on in Robot settings and start again")
    pendingSaid.push(text); addMsg("you", text)
    await bus.send("b1_say", "std_msgs.String", { data: text })
}
$("ask").addEventListener("submit", (e) => { e.preventDefault(); say($("ask-in").value); $("ask-in").value = "" })
for (const b of document.querySelectorAll("#sugg button")) b.addEventListener("click", () => say(b.textContent))

// -- remote check -------------------------------------------------------------------------------------------------------
let recording = null
function sampleOf(s) {
    const r = s.remote || {}, v = s.velocity || [0, 0, 0]
    return { t: performance.now(), lx: r.lx || 0, ly: r.ly || 0, rx: r.rx || 0, vx: v[0], vy: v[1], wz: v[2], mode: s.mode, buttons: r.buttons || [] }
}
function placeDot(pad, x, y) { const i = pad.querySelector("i"); i.style.left = `${50 + x * 45}%`; i.style.top = `${50 - y * 45}%` }
function renderRemoteLive() {
    const s = status; if (!s || !s.remote) return
    const r = s.remote
    if (!padDrag) placeDot($("pad-l"), r.lx, r.ly)
    placeDot($("pad-r"), r.rx, r.ry)
    $("pad-l-v").textContent = `${f(r.lx)} ${f(r.ly)}`; $("pad-r-v").textContent = `${f(r.rx)} ${f(r.ry)}`
    const v = s.velocity || []
    const monitor = (s.flags || []).includes("MONITOR_ONLY")
    $("rc-live").innerHTML = [
        ["Who drives", s.has_control ? "DimOS" : monitor ? "the remote (relay in monitor mode)" : "the remote"],
        ["Buttons", (r.buttons || []).join(" ") || "none"],
        ["Mode", (s.mode || "–").replace(/_/g, " ")],
        ["Robot's velocity", `${f(v[0])} fwd · ${f(v[1])} side m/s · ${f(v[2])} rad/s`],
    ].map(([a, b]) => `<tr><th>${a}</th><td>${b}</td></tr>`).join("")
    if (recording) $("rc-state").textContent = `Recording: ${Math.max(0, Math.ceil(20 - (performance.now() - recording.start) / 1000))} s left. Push the left stick only forward, 2 s at a time, and let go in between.`
}
$("rc-rec").addEventListener("click", () => {
    if (!status) return toast("No robot status: start the robot first")
    if (recording) return
    recording = { start: performance.now(), samples: [] }
    $("rc-rec").disabled = true; $("rc-verdict").innerHTML = ""
    setTimeout(() => {
        const rows = verdict(recording.samples)
        recording = null; $("rc-rec").disabled = false
        $("rc-state").textContent = "Done. Record again to compare."
        $("rc-verdict").innerHTML = rows.map(([cls, side, text]) => `<tr><td><b class="${cls}">${{ ok: "OK", bad: "PROBLEM", warn: "CHECK" }[cls]}</b></td><td>${side}</td><td>${text}</td></tr>`).join("")
    }, 20000)
})

/** Which side a joystick problem is on, from what the robot received (the remote's values) and what it did. */
export function verdict(samples) {
    const rows = []
    const mean = (xs, k) => xs.reduce((a, s) => a + s[k], 0) / Math.max(1, xs.length)
    const rest = samples.filter((s) => Math.abs(s.ly) < 0.15 && Math.abs(s.lx) < 0.15 && Math.abs(s.rx) < 0.15)
    if (rest.length >= 5) {
        const off = { ly: mean(rest, "ly"), lx: mean(rest, "lx"), rx: mean(rest, "rx") }
        const worst = Math.max(...Object.values(off).map(Math.abs))
        rows.push(worst > 0.04
            ? ["bad", "Remote", `The sticks are off-centre at rest (forward ${f(off.ly)}, sideways ${f(off.lx)}, turn ${f(off.rx)}). With no hand on it the robot creeps. Recalibrate the remote or try another one.`]
            : ["ok", "Remote", "The sticks centre at rest."])
    } else rows.push(["warn", "Remote", "Leave the sticks alone for a few seconds too, so their centre can be checked."])
    // presses: runs of samples with the left stick pushed along y
    const presses = []
    let cur = null
    for (const s of samples) {
        if (Math.abs(s.ly) > 0.3) { if (!cur) { cur = []; presses.push(cur) } cur.push(s) } else cur = null
    }
    const real = presses.filter((p) => p.length >= 4)
    if (real.length < 2) { rows.push(["warn", "–", "Push the left stick forward at least 3 times, about 2 s each, while recording."]); return rows }
    const backward = real.filter((p) => mean(p, "ly") < 0)
    rows.push(backward.length
        ? ["bad", "Remote", `${backward.length} of ${real.length} forward pushes arrived at the robot as backward. The remote or its radio sends the wrong direction: re-pair or replace the remote.`]
        : ["ok", "Remote", `All ${real.length} pushes arrived as forward.`])
    const fwd = real.filter((p) => mean(p, "ly") > 0)
    const walking = fwd.filter((p) => p.some((s) => s.mode === "walk"))
    if (!walking.length) { rows.push(["warn", "Robot", "The robot was not walking during the pushes. Press START on the remote first (stand, then walk)."]); return rows }
    const settled = (p) => p.slice(Math.min(3, p.length - 1))
    const reversed = walking.filter((p) => mean(settled(p), "vx") < -0.05)
    const stuck = walking.filter((p) => Math.abs(mean(settled(p), "vx")) <= 0.05)
    if (reversed.length) rows.push(["bad", "Robot", `${reversed.length} of ${walking.length} times the robot walked backward although it received forward. That is the robot's side (its locomotion), not the remote: contact Unitree support with this result.`])
    if (stuck.length) rows.push(["warn", "Robot", `${stuck.length} of ${walking.length} times it received forward but hardly moved. Something in the way, or not walking yet? Record again with 3 m of clear floor ahead.`])
    if (!reversed.length && !stuck.length) rows.push(["ok", "Robot", "It walked forward every time it received forward."])
    const cross = mean(walking.flat(), "lx")
    if (Math.abs(cross) > 0.1) rows.push(["bad", "Remote", `Pushing forward also reads as sideways (${f(cross)}). The stick is worn or off-axis, so the robot walks diagonally.`])
    const straight = walking.filter((p) => Math.abs(mean(p, "lx")) < 0.08).map(settled).flat().filter((s) => s.vx > 0.1)
    if (straight.length >= 4) {
        const vx = mean(straight, "vx"), vy = mean(straight, "vy"), wz = mean(straight, "wz")
        const ratio = vx > 0.05 ? Math.abs(vy) / vx : 0
        rows.push(ratio > 0.15
            ? ["bad", "Robot", `With a straight stick it moves ${Math.round(ratio * 100)} cm sideways per metre forward. The robot's side: try another floor, check the feet and legs, then a Unitree calibration.`]
            : ["ok", "Robot", `Walks straight (${Math.round(ratio * 100)} cm sideways per metre).`])
        if (Math.abs(wz) > 0.12) rows.push(["warn", "Robot", `It turns while walking straight (${f(wz)} rad/s).`])
    }
    return rows
}

// rehearsal in the simulation: the simulated remote, monitor mode and faults
const FAULTS = { none: {}, flip: { ly_flip_chance: 0.5 }, offset: { stick_offset_ly: 0.09, stick_offset_lx: 0.05 }, reverse: { reverse_chance: 0.5 }, drift: { lateral_drift: 0.25 } }
async function simCommand(data) {
    if (!isRunning() || bus.domain !== "b1-sim") return toast("Start the simulation first")
    await bus.send("sim_command", "std_msgs.String", { data: JSON.stringify(data) })
}
function renderSim() {
    if (!simState) return
    $("sim-monitor").setAttribute("aria-pressed", String(!!simState.monitor))
    $("pad-l").classList.toggle("drag", !!simState.monitor)
}
$("sim-monitor").addEventListener("click", () => simCommand({ action: "monitor", on: !(simState && simState.monitor) }))
$("sim-fault").addEventListener("change", (e) => simCommand({ action: "faults", faults: FAULTS[e.target.value] }))
let hand = { lx: 0, ly: 0 }, padDrag = false, handTimer = null
$("sim-start").addEventListener("click", async () => {
    await simCommand({ action: "remote", ...hand, buttons: 4 })
    setTimeout(() => simCommand({ action: "remote", ...hand, buttons: 0 }), 200)
})
const padL = $("pad-l")
padL.addEventListener("pointerdown", (e) => {
    if (settings.mode !== "sim" || !(simState && simState.monitor)) return
    padDrag = true; padL.setPointerCapture(e.pointerId); movePad(e)
    handTimer = setInterval(() => simCommand({ action: "remote", ...hand, buttons: 0 }), 100)
})
padL.addEventListener("pointermove", (e) => { if (padDrag) movePad(e) })
for (const ev of ["pointerup", "pointercancel"]) padL.addEventListener(ev, () => {
    if (!padDrag) return
    padDrag = false; clearInterval(handTimer); hand = { lx: 0, ly: 0 }; placeDot(padL, 0, 0)
    simCommand({ action: "remote", lx: 0, ly: 0, buttons: 0 })
})
function movePad(e) {
    const r = padL.getBoundingClientRect()
    const clamp = (v) => Math.max(-1, Math.min(1, v))
    hand = { lx: clamp(((e.clientX - r.left) / r.width - 0.5) / 0.45), ly: clamp(-((e.clientY - r.top) / r.height - 0.5) / 0.45) }
    placeDot(padL, hand.lx, hand.ly)
}

// -- start ----------------------------------------------------------------------------------------------------------------
bus.setDomain(domainOf(settings.mode))
resubscribe()
renderMode()
renderFollow()
renderDances()
pollActive()
setInterval(pollActive, 1500)
bus.onState((state) => { if (state !== "connected" && held.size) releaseAll() })

// read-only state for the checks (tools/app_check.py) and for a curious console
window.b1App = {
    get run() { return { ...run } },
    get status() { return status },
    get sim() { return simState },
    get detections() { return detections },
    get follow() { return follow },
    get map() { return { ...map.stats(), mapAgeMs: performance.now() - mapAt, lidarAgeMs: performance.now() - lidarAt } },
    get camFps() { return camFrames.length / 2 },
    get held() { return [...held] },
    get drive() { return drive ? { ...drive.status } : null },
    get domain() { return bus.domain },
    get goal() { return goal },
    project: (x, y, z) => map.project(x, y, z),
    goTo: (x, y, yaw = 0) => sendGoal(x, y, yaw),
    verdict,
}
