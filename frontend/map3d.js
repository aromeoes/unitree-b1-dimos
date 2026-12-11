// The 3D view: DimOS's global map (coloured by height), the latest lidar scan, the B1 (Unitree's meshes, legs from
// joint_state) at its odometry pose, the planned path and the goal. Z is up, metres, the odometry frame ("world").
import * as THREE from "three"
import { OrbitControls } from "./vendor/three/OrbitControls.js"
import { OBJLoader } from "./vendor/three/OBJLoader.js"

const HIP = { FR: [0.3455, -0.072], FL: [0.3455, 0.072], RR: [-0.3455, -0.072], RL: [-0.3455, 0.072] }
// MuJoCo's hip mesh quaternions (w x y z) from sim/scene.py, as three.js quaternions (x y z w)
const HIP_QUAT = { FR: [1, 0, 0, 0], FL: [0, 0, 0, 1], RR: [0, 0, 1, 0], RL: [0, 1, 0, 0] }
const STAND = { hip: 0, thigh: 0.72, calf: -1.45 }

/** xyz of a decoded sensor_msgs.PointCloud2 (float32 x, y, z fields), every `stride`-th point. */
export function cloudXYZ(msg, stride = 1) {
    const fields = msg.fields || []
    const off = (n) => { const f = fields.find((g) => g.name === n); return f ? f.offset : -1 }
    const ox = off("x"), oy = off("y"), oz = off("z")
    const step = msg.point_step, data = msg.data
    if (ox < 0 || oy < 0 || oz < 0 || !step || !data) return new Float32Array(0)
    const n = Math.floor(data.length / step)
    const view = new DataView(data.buffer, data.byteOffset, data.byteLength)
    const little = !msg.is_bigendian
    const out = new Float32Array(Math.ceil(n / stride) * 3)
    let k = 0
    for (let i = 0; i < n; i += stride) {
        const b = i * step
        const x = view.getFloat32(b + ox, little), y = view.getFloat32(b + oy, little), z = view.getFloat32(b + oz, little)
        if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue
        out[k++] = x; out[k++] = y; out[k++] = z
    }
    return out.subarray(0, k)
}

function cssColor(name, fallback) {
    const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim()
    return v || fallback
}

export function createMap(container, { onGoal } = {}) {
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false })
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
    container.appendChild(renderer.domElement)
    const scene = new THREE.Scene()
    scene.background = new THREE.Color(cssColor("--view", "#070707"))
    const camera = new THREE.PerspectiveCamera(50, 1, 0.05, 200)
    camera.up.set(0, 0, 1)
    camera.position.set(-6, -7, 8)
    const controls = new OrbitControls(camera, renderer.domElement)
    controls.target.set(2, 0, 0)
    controls.enableDamping = true
    controls.dampingFactor = 0.12
    controls.maxPolarAngle = Math.PI * 0.49

    scene.add(new THREE.HemisphereLight(0xffffff, 0x303030, 1.6))
    const sun = new THREE.DirectionalLight(0xffffff, 1.6)
    sun.position.set(-4, -6, 10)
    scene.add(sun)

    const grid = new THREE.GridHelper(40, 40, 0x3a3a3a, 0x1e1e1e)
    grid.rotation.x = Math.PI / 2
    scene.add(grid)

    // the map: one Points object, refilled in place
    const mapGeo = new THREE.BufferGeometry()
    const mapMat = new THREE.PointsMaterial({ size: 0.06, vertexColors: true, sizeAttenuation: true })
    const mapPts = new THREE.Points(mapGeo, mapMat)
    mapPts.frustumCulled = false
    scene.add(mapPts)
    const lidarGeo = new THREE.BufferGeometry()
    const lidarMat = new THREE.PointsMaterial({ size: 0.045, color: new THREE.Color(cssColor("--frustum", "#7E9AFF")), sizeAttenuation: true })
    const lidarPts = new THREE.Points(lidarGeo, lidarMat)
    lidarPts.frustumCulled = false
    scene.add(lidarPts)

    // path and goal
    const pathGeo = new THREE.BufferGeometry()
    const pathLine = new THREE.Line(pathGeo, new THREE.LineBasicMaterial({ color: new THREE.Color(cssColor("--sim", "#1B3AFF")).offsetHSL(0, 0, 0.18) }))
    pathLine.frustumCulled = false
    scene.add(pathLine)
    const goal = new THREE.Mesh(new THREE.RingGeometry(0.22, 0.3, 40), new THREE.MeshBasicMaterial({ color: 0xffffff, side: THREE.DoubleSide }))
    goal.visible = false
    scene.add(goal)

    // the robot
    const robot = new THREE.Group()
    scene.add(robot)
    const legs = {}
    const bodyMat = new THREE.MeshStandardMaterial({ color: 0x8b8e94, roughness: 0.55, metalness: 0.2 })
    const calfMat = new THREE.MeshStandardMaterial({ color: 0x4a4c50, roughness: 0.6, metalness: 0.2 })
    const loader = new OBJLoader()
    const load = (name, mat) => new Promise((resolve) => loader.load(`assets/b1/${name}.obj`, (obj) => {
        obj.traverse((m) => { if (m.isMesh) m.material = mat })
        resolve(obj)
    }, undefined, () => resolve(new THREE.Group())))
    Promise.all(["trunk", "hip", "thigh", "thigh_mirror", "calf"].map((n) => load(n, n === "calf" ? calfMat : bodyMat))).then(([trunk, hip, thigh, thighM, calf]) => {
        robot.add(trunk)
        const dock = new THREE.Mesh(new THREE.BoxGeometry(0.28, 0.2, 0.07), new THREE.MeshStandardMaterial({ color: 0x6a6d72, roughness: 0.8 }))
        dock.position.set(-0.05, 0, 0.125)
        robot.add(dock)
        for (const leg of Object.keys(HIP)) {
            const side = leg[1] === "R" ? -1 : 1
            const hipJ = new THREE.Group(); hipJ.position.set(HIP[leg][0], HIP[leg][1], 0); robot.add(hipJ)
            const hipMesh = hip.clone(); hipMesh.quaternion.set(...HIP_QUAT[leg]); hipJ.add(hipMesh)
            const thighJ = new THREE.Group(); thighJ.position.set(0, side * 0.12675, 0); hipJ.add(thighJ)
            thighJ.add((side < 0 ? thighM : thigh).clone())
            const calfJ = new THREE.Group(); calfJ.position.set(0, 0, -0.35); thighJ.add(calfJ)
            calfJ.add(calf.clone())
            const foot = new THREE.Mesh(new THREE.SphereGeometry(0.04, 12, 8), calfMat); foot.position.set(0, 0, -0.35); calfJ.add(foot)
            legs[leg] = { hipJ, thighJ, calfJ }
            setLeg(leg, STAND.hip, STAND.thigh, STAND.calf)
        }
    })
    function setLeg(leg, hipA, thighA, calfA) {
        const l = legs[leg]; if (!l) return
        l.hipJ.rotation.set(hipA, 0, 0)
        l.thighJ.rotation.set(0, thighA, 0)
        l.calfJ.rotation.set(0, calfA, 0)
    }
    robot.position.set(0, 0, 0.58)   // the odometry frame starts where the robot booted

    const state = { follow: true, goMode: false, floor: false, raw: null, mapCount: 0, lidarCount: 0, size: [0, 0] }

    function colourByHeight(xyz) {
        const n = xyz.length / 3, col = new Float32Array(xyz.length)
        const c = new THREE.Color()
        for (let i = 0; i < n; i++) {
            const z = xyz[i * 3 + 2]
            const t = Math.max(0, Math.min(1, (z + 0.05) / 2.2))
            c.setHSL(0.62 - 0.62 * t, 0.75, 0.42 + 0.18 * t)
            col[i * 3] = c.r; col[i * 3 + 1] = c.g; col[i * 3 + 2] = c.b
        }
        return col
    }

    const api = {
        setMap(raw) {
            state.raw = raw
            let xyz = raw
            if (!state.floor) {   // the floor: the lidar sees it when the body tilts (dances); hidden unless asked for
                const keep = new Float32Array(raw.length)
                let k = 0
                for (let i = 0; i < raw.length; i += 3) if (raw[i + 2] > 0.08) { keep[k++] = raw[i]; keep[k++] = raw[i + 1]; keep[k++] = raw[i + 2] }
                xyz = keep.subarray(0, k)
            }
            mapGeo.setAttribute("position", new THREE.BufferAttribute(xyz, 3))
            mapGeo.setAttribute("color", new THREE.BufferAttribute(colourByHeight(xyz), 3))
            mapGeo.computeBoundingSphere()
            state.mapCount = xyz.length / 3
        },
        setLidar(xyz) {
            lidarGeo.setAttribute("position", new THREE.BufferAttribute(xyz, 3))
            lidarGeo.computeBoundingSphere()
            state.lidarCount = xyz.length / 3
        },
        setPose(p, q) {
            robot.position.set(p.x, p.y, p.z)
            robot.quaternion.set(q.x, q.y, q.z, q.w)
        },
        setJoints(names, positions) {
            for (const leg of Object.keys(HIP)) {
                const i = names.indexOf(`${leg}_hip_joint`)
                if (i < 0 || positions.length < i + 3) continue
                setLeg(leg, positions[i], positions[i + 1], positions[i + 2])
            }
        },
        setPath(points) {
            const arr = new Float32Array(points.length * 3)
            points.forEach((p, i) => { arr[i * 3] = p[0]; arr[i * 3 + 1] = p[1]; arr[i * 3 + 2] = 0.04 })
            pathGeo.setAttribute("position", new THREE.BufferAttribute(arr, 3))
            pathGeo.setDrawRange(0, points.length)
        },
        setGoal(xy) {
            goal.visible = !!xy
            if (xy) goal.position.set(xy[0], xy[1], 0.03)
        },
        show(what, on) {
            if (what === "floor") { state.floor = on; if (state.raw) api.setMap(state.raw); return }
            ({ map: mapPts, lidar: lidarPts, path: pathLine })[what].visible = on
        },
        setFollow(on) { state.follow = on },
        setGoMode(on) { state.goMode = on; renderer.domElement.style.cursor = on ? "crosshair" : "" },
        resetView() {
            camera.position.set(robot.position.x - 6, robot.position.y - 4, 5)
            controls.target.copy(robot.position)
        },
        stats() { return { map: state.mapCount, lidar: state.lidarCount } },
        /** Where a world point is on the screen (page pixels), or null when it is behind the camera. */
        project(x, y, z = 0) {
            const v = new THREE.Vector3(x, y, z).project(camera)
            if (v.z > 1) return null
            const r = renderer.domElement.getBoundingClientRect()
            return [r.left + ((v.x + 1) / 2) * r.width, r.top + ((1 - v.y) / 2) * r.height]
        },
    }

    // click to go: a click (not a drag) on the floor while "Go to" is on
    let down = null
    renderer.domElement.addEventListener("pointerdown", (e) => { down = [e.clientX, e.clientY] })
    renderer.domElement.addEventListener("pointerup", (e) => {
        if (!state.goMode || !down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 5) return
        const r = renderer.domElement.getBoundingClientRect()
        const ndc = new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1)
        const ray = new THREE.Raycaster(); ray.setFromCamera(ndc, camera)
        const hit = new THREE.Vector3()
        if (ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), 0), hit) && onGoal) {
            const yaw = Math.atan2(hit.y - robot.position.y, hit.x - robot.position.x)
            onGoal(hit.x, hit.y, yaw)
        }
    })

    let last = robot.position.clone()
    function frame() {
        const w = container.clientWidth, h = container.clientHeight
        if (w !== state.size[0] || h !== state.size[1]) {
            state.size = [w, h]
            renderer.setSize(w, h, false)
            camera.aspect = w / Math.max(1, h)
            camera.updateProjectionMatrix()
        }
        if (state.follow) {
            const d = robot.position.clone().sub(last)
            camera.position.add(d); controls.target.add(d)
        }
        last = robot.position.clone()
        controls.update()
        renderer.render(scene, camera)
        requestAnimationFrame(frame)
    }
    requestAnimationFrame(frame)
    return api
}
