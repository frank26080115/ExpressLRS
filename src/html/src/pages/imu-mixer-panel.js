import {html, LitElement, nothing} from 'lit'
import {customElement} from 'lit/decorators.js'
import {elrsState, saveConfig} from '../utils/state.js'

const channels = Array.from({length: 16}, (_, i) => `CH${i + 1}`)
const mixChannels = ['Automatic / unassigned', ...channels]
const switchChannels = ['Disabled', ...channels]
const modes = ['Off', 'Pre-mix (requires Custom Mixer)', 'Post-mix (left and right)']

// Scalar-first [w, x, y, z] rotations from the indicated sensor axis to +Z.
const s = Math.SQRT1_2
const orientations = [
    ['custom', null],
    ['Z is up',   [1, 0, 0, 0]],
    ['Z is down', [0, 1, 0, 0]],
    ['X is up',   [s, 0, -s, 0]],
    ['X is down', [s, 0, s, 0]],
    ['Y is up',   [s, s, 0, 0]],
    ['Y is down', [s, -s, 0, 0]]
]

// Sensor-to-world times the inverse of the selected sensor-to-robot rotation.
function mounted([w, x, y, z], [a, b, c, d]) {
    return [
        w*a + x*b + y*c + z*d,
        x*a - w*b - y*d + z*c,
        y*a - w*c - z*b + x*d,
        z*a - w*d - x*c + y*b
    ]
}

function angles(q) {
    const length = Math.hypot(...q)
    const [w, x, y, z] = q.map(value => value / length)
    const sinPitch = 2 * (w*y - z*x)
    const radians = [
        Math.atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y)),
        Math.asin(Math.max(-1, Math.min(1, sinPitch))),
        Math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    ]
    return radians.map(angle => (angle * 180 / Math.PI).toFixed(1).replace(/^-0\.0$/, '0.0'))
}

@customElement('imu-mixer-panel')
class ImuMixerPanel extends LitElement {
    mixer = elrsState.config['imu-mixer']
    orientation = this.mixer.preset_orientation
    mode = this.mixer.imu_mix_mode
    calibrationId = null
    pendingMount = null
    message = ''
    sensorName = ''
    readError = ''

    createRenderRoot() {
        return this
    }

    connectedCallback() {
        super.connectedCallback()
        this.readImu()
        this.timer = setInterval(() => this.readImu(), 500)
    }

    disconnectedCallback() {
        clearInterval(this.timer)
        this.request?.abort()
        this.request = null
        super.disconnectedCallback()
    }

    async readImu(calibrate = false) {
        if (this.request && !calibrate) return
        this.request?.abort()
        const request = new AbortController()
        this.request = request
        const timeout = setTimeout(() => request.abort(), 3000)
        if (calibrate) {
            this.pendingMount = null
            this.calibrationId = null
            this.message = 'Starting mounting calibration…'
            this.starting = true
            this.requestUpdate()
        }
        try {
            const response = await fetch(`/imu?cmd=${calibrate ? 'calibrate' : 'data'}`, {
                cache: 'no-store', signal: request.signal
            })
            if (calibrate && response.status === 409) {
                const message = await response.text()
                if (this.request === request) this.message = message
                return
            }
            if (!response.ok) {
                if (this.request !== request) return
                this.reading = null
                this.readError = `Receiver error (HTTP ${response.status})`
                if (calibrate) this.message = 'Unable to start calibration.'
                return
            }
            const data = await response.json()
            if (this.request !== request) return
            if (!data || typeof data !== 'object' || Array.isArray(data) ||
                (data.quaternion != null && (!Array.isArray(data.quaternion) ||
                    data.quaternion.length !== 4 || !data.quaternion.every(Number.isFinite)))) {
                throw new SyntaxError('Invalid IMU response')
            }
            this.readError = ''
            this.sensorName = data.sensor || ''
            this.reading = data
            if (calibrate) this.calibrationId = data.calibration_id
            if (this.calibrationId != null) this.updateCalibration(data)
        } catch (error) {
            if (this.request !== request) return
            this.reading = null
            if (request.signal.aborted) this.readError = 'Network timeout'
            else if (error instanceof SyntaxError) this.readError = 'Invalid receiver response'
            else this.readError = 'Network error'
            if (calibrate) this.message = 'Unable to start calibration.'
            else if (this.calibrationId != null) this.message = 'Waiting for calibration status…'
        } finally {
            clearTimeout(timeout)
            if (this.request === request) {
                this.request = null
                this.starting = false
                this.requestUpdate()
            }
        }
    }

    updateCalibration(data) {
        if (data.calibration_id !== this.calibrationId || data.calibration === 'idle') {
            this.message = 'Calibration interrupted. Try again.'
        } else if (data.calibration === 'zeroing') {
            this.message = 'Measuring gyro drift. Keep the robot still…'
            return
        } else if (data.calibration === 'sampling') {
            this.message = 'Measuring mounting orientation. Keep the robot still…'
            return
        } else if (data.calibration === 'ready') {
            this.pendingMount = data.mount_quaternion
            this.orientation = 0
            this.querySelector('#preset_orientation').value = '0'
            this.message = ''
        } else {
            this.message = data.reason ? `Calibration stopped. ${data.reason}` : 'Motion detected. Keep the robot still and try again.'
        }
        this.calibrationId = null
    }

    liveData() {
        const data = this.reading
        let status = this.readError
        if (!status) {
            if (data === undefined) status = 'Checking IMU…'
            else if (data.error === true) status = 'IMU Error'
            else if (!data.quaternion) status = this.sensorName ? 'Waiting for data…' : 'No IMU'
        }
        const raw = status ? null : data.quaternion
        const mount = orientations[this.orientation][1] ?? this.pendingMount ?? this.mixer.calibration_quaternion
        const row = (name, q) => html`
            <tr><th scope="row">${name}</th>${q
                ? angles(q).map(value => html`<td>${value}°</td>`)
                : html`<td>—</td><td>—</td><td>—</td>`}</tr>
        `
        return html`
            <div class="imu-live">
                <table aria-label="IMU attitude">
                    <thead><tr><th></th><th>Roll</th><th>Pitch</th><th>Yaw</th></tr></thead>
                    <tbody>
                        ${row('Raw', raw)}
                        ${row('Mounted', raw && mounted(raw, mount))}
                    </tbody>
                </table>
                <div class="imu-status" role="status">
                    <strong>${this.sensorName}</strong>
                    <span>${status}</span>
                </div>
            </div>
        `
    }

    render() {
        const preMix = this.mode === 1
        const calibrating = this.starting || this.calibrationId != null ||
            ['zeroing', 'sampling'].includes(this.reading?.calibration)
        const custom = elrsState.config['custom-mixer']
        const ready = (elrsState.settings['extra-features-avail'] & (1 << 1)) &&
            custom?.ch_throttle && custom.ch_steering && (custom.ch_left || custom.ch_right)
        return html`
            <style>
                imu-mixer-panel .imu-fields {
                    display: grid;
                    grid-template-columns: repeat(auto-fit, minmax(min(100%, 16rem), 1fr));
                    column-gap: 24px;
                }
                imu-mixer-panel .imu-live {
                    font-variant-numeric: tabular-nums;
                    line-height: 1.7;
                    margin-bottom: 12px;
                    padding: 8px 12px;
                    background: #f5f5f5;
                }
                imu-mixer-panel .imu-live table {
                    width: 100%;
                    table-layout: fixed;
                    text-align: right;
                    background: transparent;
                }
                imu-mixer-panel .imu-live th { text-align: right; }
                imu-mixer-panel .imu-live th:first-child { width: 28%; text-align: left; }
                imu-mixer-panel .imu-status {
                    display: flex;
                    justify-content: space-between;
                    flex-wrap: wrap;
                    column-gap: 8px;
                }
                imu-mixer-panel .imu-status strong:empty { display: none; }
            </style>
            <div class="mui-panel mui--text-title">IMU Mixer</div>
            <div class="mui-panel">
                <form class="mui-form" @submit=${this.save} @change=${this.changeSelection}>
                    ${this.select('imu_mix_mode', 'Mixing mode', modes)}
                    ${preMix ? html`
                        <p>${ready
                            ? `Pre-mix uses throttle CH${custom.ch_throttle} and steering CH${custom.ch_steering} from Custom Mixer.`
                            : 'Pre-mix is inactive. Assign throttle, steering and at least one drive output in Custom Mixer.'}</p>
                    ` : nothing}
                    <div ?hidden=${preMix}>
                        <div class="imu-fields">
                            ${this.select('ch_left', 'Left output', mixChannels)}
                            ${this.select('ch_right', 'Right output', mixChannels)}
                        </div>
                        <p>Automatic uses the assignment from Custom Mixer, if available.</p>
                    </div>

                    <h3>Steering correction</h3>
                    <div class="imu-fields">
                        ${this.number('correction_gain', 'Correction gain (%)', {digits: 1, min: -3276.8, max: 3276.7})}
                        ${this.number('steering_intention_rate', 'Turn rate at 10% steering (°/s)', {digits: 2})}
                    </div>
                    <p>At full movement intention, 100.0% corrects the entire steering error and 50.0% corrects half.
                        A negative gain reverses the correction. Set the gain or turn rate to 0 to disable correction.</p>
                    <p>For example, if 10% steering gives 10 °/s and you command 15% but measure only 10 °/s,
                        a gain of 100.0% adds 5% of stick travel. A gain of 50.0% adds 2.5%.</p>
                    <p>Record the robot spinning steadily at 10% steering. Divide 360 by the seconds per full turn.
                        For example, one turn in 2 seconds gives <strong>180 °/s</strong>.</p>
                    <p>If you measured at 20% steering, enter half the measured rate. At 5%, enter twice the measured rate.</p>
                    <h3>Movement intention</h3>
                    <p>Correction ramps from zero at the start point to full gain at the maximum. Both values range from 0 to 500.</p>
                    <div class="imu-fields">
                        ${this.number('movement_intention_start', 'Movement intention start')}
                        ${this.number('movement_intention_max', 'Movement intention max')}
                    </div>

                    <h3>IMU mounting</h3>
                    ${this.select('preset_orientation', 'Mounting orientation', orientations.map(([label]) => label))}
                    ${this.liveData()}
                    <p>Place the robot on a level surface and keep it still until calibration finishes (about 1–2 seconds).
                        The receiver measures gyro drift for this session before setting the up axis, unless the IMU already compensates for drift.
                        Yaw is relative and may drift.</p>
                    <button type="button" class="mui-btn mui-btn--primary" ?disabled=${!this.reading?.quaternion || calibrating}
                            @click=${() => this.readImu(true)}>Calibrate mounting</button>
                    <div role="status">${this.message || (this.pendingMount ? 'Custom mounting measured. Save with custom selected to apply it.' : '')}</div>
                    <h3>Runtime switches</h3>
                    <div class="imu-fields">
                        ${this.select('ch_switch', 'IMU mixer enable switch', switchChannels)}
                        ${this.select('ch_calibration', 'Gyro drift calibration switch', switchChannels)}
                    </div>
                    <p>With the robot still, switch from low to high to zero gyro drift for this session. This leaves the mounting calibration unchanged.</p>
                    <button type="submit" class="mui-btn mui-btn--primary" ?disabled=${calibrating}>Save</button>
                </form>
            </div>
        `
    }

    select(name, label, options) {
        return html`
            <div class="mui-select">
                <select name=${name} id=${name}>
                    ${options.map((text, i) => html`
                        <option value=${i} ?selected=${i === this.mixer[name]}>${text}</option>
                    `)}
                </select>
                <label for=${name}>${label}</label>
            </div>
        `
    }

    changeSelection(event) {
        if (event.target.name === 'imu_mix_mode') {
            this.mode = Number(event.target.value)
            this.requestUpdate()
        } else if (event.target.name === 'preset_orientation') {
            this.orientation = Number(event.target.value)
            this.requestUpdate()
        }
    }

    number(name, label, {digits = 0, min = digits ? nothing : 0, max = digits ? nothing : 500} = {}) {
        const value = name === 'correction_gain' ? this.mixer[name] / 10 : this.mixer[name]
        return html`
            <div class="mui-textfield">
                <input type="number" name=${name} id=${name} required
                       min=${min} max=${max} step=${1 / 10 ** digits} .value=${value.toFixed(digits)}
                       @change=${digits ? this.formatDecimal : nothing}>
                <label for=${name}>${label}</label>
            </div>
        `
    }

    formatDecimal(event) {
        const input = event.target
        const digits = input.name === 'correction_gain' ? 1 : 2
        if (Number.isFinite(input.valueAsNumber)) input.value = input.valueAsNumber.toFixed(digits)
    }

    configValue(name, value) {
        // Firmware stores gain in tenths of a percent.
        return name === 'correction_gain' ? Math.round(Number(value) * 10) : Number(value)
    }

    checkChanged() {
        const form = this.querySelector('form')
        return !!this.pendingMount || !form.checkValidity() || Array.from(new FormData(form)).some(([key, value]) =>
            this.configValue(key, value) !== Number(this.mixer[key].toFixed(2)))
    }

    save(event) {
        event.preventDefault()
        const mixer = {...this.mixer}
        for (const [name, value] of new FormData(event.target)) mixer[name] = this.configValue(name, value)
        if (mixer.preset_orientation === 0 && this.pendingMount) mixer.calibration_quaternion = this.pendingMount
        saveConfig({'imu-mixer': mixer}, () => {
            this.mixer = mixer
            this.pendingMount = null
            this.message = ''
            this.requestUpdate()
        })
    }
}
