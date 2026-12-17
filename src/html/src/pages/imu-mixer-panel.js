import {html, LitElement, nothing} from 'lit'
import {customElement} from 'lit/decorators.js'
import {elrsState, saveConfig} from '../utils/state.js'

const channels = Array.from({length: 32}, (_, i) => `CH${i + 1}`)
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

@customElement('imu-mixer-panel')
class ImuMixerPanel extends LitElement {
    mixer = elrsState.config['imu-mixer']
    mode = this.mixer.imu_mix_mode
    driftChannel = this.mixer.ch_calibration
    calibrationId = null
    pendingMount = null
    message = ''

    createRenderRoot() {
        return this
    }

    connectedCallback() {
        super.connectedCallback()
        this.readImu()
        this.timer = setInterval(() => this.readImu(), 1000)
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
            this.message = 'Starting mounting calibration…'
            this.starting = true
            this.requestUpdate()
        }
        try {
            const response = await fetch(`/imu?cmd=${calibrate ? 'calibrate' : 'data'}`, {
                cache: 'no-store', signal: request.signal
            })
            if (!response.ok) throw new Error(await response.text())
            const data = await response.json()
            if (this.request !== request) return
            this.reading = data
            if (calibrate) this.calibrationId = data.calibration_id
            if (this.calibrationId != null) this.updateCalibration(data)
        } catch (error) {
            if (this.request !== request) return
            this.reading = null
            if (calibrate) this.message = error.message || 'Unable to start calibration.'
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
        } else if (data.calibration === 'sampling') {
            this.message = 'Measuring mounting orientation. Keep the robot still…'
            return
        } else if (data.calibration === 'ready') {
            this.pendingMount = data.mount_quaternion
            this.querySelector('#orientation').value = '0'
            this.message = ''
        } else {
            this.message = 'Motion detected. Keep the robot still and try again.'
        }
        this.calibrationId = null
    }

    liveData() {
        const data = this.reading
        if (data === undefined) return html`<p>Checking IMU…</p>`
        if (!data) return html`<p>Unable to read the IMU. Retrying…</p>`
        if (!data.sensor) return html`<p>${data.i2c_enabled ? 'No IMU detected. Retrying…' : 'I²C is disabled. Configure SDA and SCL in Connections.'}</p>`
        const vector = (values, digits) => values.map(value => value.toFixed(digits)).join(', ')
        return html`
            <div class="imu-live">
                <strong>${data.sensor}</strong>
                <div>Yaw with saved mounting <b>${data.yaw_deg.toFixed(1)}°</b> · Turn rate ${data.yaw_rate_dps.toFixed(2)} °/s</div>
                <div>Sensor quaternion (w, x, y, z) ${vector(data.quaternion, 4)}</div>
                <details>
                    <summary>Sensor readings (X, Y, Z)</summary>
                    <div>Acceleration (m/s²) ${vector(data.accel_mps2, 2)}</div>
                    <div>Gyro (°/s) ${vector(data.gyro_dps, 2)}</div>
                    <div>Raw acceleration ${data.accel_raw.join(', ')}</div>
                    <div>Raw gyro ${data.gyro_raw.join(', ')}</div>
                </details>
            </div>
        `
    }

    render() {
        const preMix = this.mode === 1
        const calibrating = this.starting || this.reading?.calibration === 'sampling'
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
                    padding: 12px;
                    margin-bottom: 12px;
                    background: #f5f5f5;
                }
                imu-mixer-panel summary { cursor: pointer; }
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
                        ${this.number('correction_gain', 'Correction gain', true)}
                        ${this.number('steering_intention_rate', 'Turn rate at 10% steering (°/s)', true)}
                    </div>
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
                    ${this.select('orientation', 'Mounting orientation', orientations.map(([label]) => label))}
                    ${this.liveData()}
                    <p>Yaw is relative and may drift. Mounting calibration sets the up axis. Place the robot on a level surface and hold it still for one second.</p>
                    <button type="button" class="mui-btn mui-btn--primary" ?disabled=${!this.reading?.sensor || calibrating}
                            @click=${() => this.readImu(true)}>Calibrate mounting</button>
                    <div role="status">${this.message || (this.pendingMount ? 'Custom mounting measured. Save with custom selected to apply it.' : '')}</div>
                    <h3>Runtime switches</h3>
                    <div class="imu-fields">
                        ${this.select('ch_switch', 'IMU mixer enable switch', switchChannels)}
                        ${this.select('ch_calibration', 'Gyro drift calibration switch', switchChannels)}
                    </div>
                    ${this.driftChannel > 16
                        ? html`<p role="alert">Choose CH1–CH16 for gyro drift calibration. This receiver only reads 16 RC inputs.</p>`
                        : html`<p>With the robot still, switch from low to high to zero gyro drift for this session. This leaves the mounting calibration unchanged.</p>`}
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
        } else if (event.target.name === 'ch_calibration') {
            this.driftChannel = Number(event.target.value)
            this.requestUpdate()
        }
    }

    number(name, label, decimal = false) {
        return html`
            <div class="mui-textfield">
                <input type="number" name=${name} id=${name} required
                       min=${decimal ? nothing : 0} max=${decimal ? nothing : 500}
                       step=${decimal ? 0.01 : 1} .value=${this.mixer[name].toFixed(decimal ? 2 : 0)}
                       @change=${decimal ? this.formatDecimal : nothing}>
                <label for=${name}>${label}</label>
            </div>
        `
    }

    formatDecimal(event) {
        const input = event.target
        if (Number.isFinite(input.valueAsNumber)) input.value = input.valueAsNumber.toFixed(2)
    }

    checkChanged() {
        const form = this.querySelector('form')
        return !!this.pendingMount || !form.checkValidity() || Array.from(new FormData(form)).some(([key, value]) =>
            Number(value) !== Number(this.mixer[key].toFixed(2)))
    }

    save(event) {
        event.preventDefault()
        const mixer = {...this.mixer}
        for (const [name, value] of new FormData(event.target)) mixer[name] = Number(value)
        if (mixer.orientation === 0 && this.pendingMount) mixer.custom_quaternion = this.pendingMount
        mixer.calibration_quaternion = orientations[mixer.orientation][1] ?? mixer.custom_quaternion
        saveConfig({'imu-mixer': mixer}, () => {
            this.mixer = mixer
            this.pendingMount = null
            this.message = ''
            this.requestUpdate()
        })
    }
}
