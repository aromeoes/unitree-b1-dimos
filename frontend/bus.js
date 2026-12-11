// The page's link to DimOS: topics through Desktop's zenoh-gateway (dim-app, vendored), decoded with the dimos
// gateway's codec. Each run lives in its own zenoh domain: keys are dimos-domains/<domain>/<topic>/<type>.
import { DimApp } from "./vendor/dim-app/dim_app.js"

const app = new DimApp({ msgDecodeEndpoint: "../../gateways/dimos/msgs.js", connectOptions: { heartbeatHz: 5 } })
let domain = "b1-sim"
const keyOf = (topic, type) => `dimos-domains/${domain}/${topic}/${type ?? "*"}`
const once = new Map()   // one plain publisher per key, for one-off commands
function publisherOf(key) {
    let pub = once.get(key)
    if (!pub || pub.closed || pub.state === "rejected" || pub.state === "closed") { pub = app.zenoh.client.publisher(key, {}); once.set(key, pub) }
    return pub
}

export const bus = {
    app,
    get domain() { return domain },
    setDomain(name) { domain = name },
    /** Decoded messages of a topic; returns the unsubscribe function. */
    subscribe(topic, callback, options = {}) {
        const { type, ...rest } = options
        return app.subscribeKey(keyOf(topic, type), callback, rest)
    },
    /**
     * Declares the publishers of one-off commands ahead of their first use: a message put on a publisher declared that
     * same moment can be lost while the route to the subscribers is set up, and the first E-STOP must not be.
     * Declaring sends nothing.
     */
    async prepare(list) {
        await app.zenoh.ready
        for (const [topic, type] of list) publisherOf(keyOf(topic, type))
    },
    /** Sends one message (a click: a dance, a mode change, a goal). */
    async send(topic, type, value) {
        const msgs = await app.msgsReady
        await app.zenoh.ready
        const key = keyOf(topic, type)
        const bytes = msgs.lookup(type).encode(value)
        try { publisherOf(key).put(bytes) } catch (_) { once.delete(key); publisherOf(key).put(bytes) }
    },
    /**
     * A command publisher that is silent until put(): put(value) sends, stop() sends the stop value. The gateway
     * publishes the stop value itself if this page goes away while a command is held (deadman).
     */
    async publisher(topic, type, stopValue) {
        const msgs = await app.msgsReady
        const msgType = msgs.lookup(type)
        await app.zenoh.ready
        const key = keyOf(topic, type)
        let raw = null, armed = false
        const status = { recreated: 0, error: null, tripped: 0 }
        const stopBytes = stopValue === undefined ? null : msgType.encode(stopValue)
        // The gateway fires a publisher's deadman when this page misses heartbeats (a starved or sleeping tab): the
        // stop value is published and that publisher is "tripped" for good. A tripped (or closed, or rejected) one
        // is dropped here and a new one made at the next command, with its deadman armed again.
        const usable = () => raw && !raw.tripped && !raw.closed && raw.state !== "rejected" && raw.state !== "closed"
        const drop = () => { if (raw) { if (raw.tripped) status.tripped++; try { raw.close?.() } catch (_) { /* gone already */ } } raw = null; armed = false }
        const ensure = () => { if (raw && !usable()) { drop(); status.recreated++ } return (raw ??= app.zenoh.client.publisher(key, {})) }
        const arm = () => { if (stopBytes && !armed) { armed = true; const mine = raw; Promise.resolve().then(() => mine.setDeadman?.(stopBytes)).catch(() => { if (raw === mine) armed = false }) } }
        return {
            key,
            status,
            /** Sends. Returns true; "tripped" when the gateway had fired the deadman (nothing sent); false on error. */
            put(value) {
                if (raw && raw.tripped) { drop(); status.recreated++; return "tripped" }
                const bytes = msgType.encode(value)
                try { ensure().put(bytes) } catch (first) {
                    drop(); status.recreated++
                    try { ensure().put(bytes) } catch (second) { status.error = String(second && second.message || second); drop(); return false }
                }
                status.error = null
                arm()
                return true
            },
            stop() {
                if (!raw) return
                if (!usable()) { drop(); return }   // tripped: the gateway has already published the stop value
                try {
                    if (stopBytes) raw.put(stopBytes)
                    if (armed) { armed = false; Promise.resolve(raw.clearDeadman?.()).catch(() => {}) }
                } catch (_) { drop() }
            },
            close() { drop() },
        }
    },
    onState(listener) { return app.zenoh.onState(listener) },
}
window.b1Bus = bus
