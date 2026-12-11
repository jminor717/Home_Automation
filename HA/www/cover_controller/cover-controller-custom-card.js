import {
	LitElement,
	html,
	css,
} from "https://unpkg.com/lit-element@2.0.1/lit-element.js?module";

class CoverControllerCustomCard extends LitElement {
	static get properties() {
		return {
			hass: {},
			config: {},
			updating: {},
			error: {},
		};
	}

	static get styles() {
		return css`
			.card { padding: 16px; }
			h2 { margin: 0 0 12px; font-size: 1.2rem; }
			.header { display: flex; align-items: center; justify-content: space-between; gap: 12px; flex-wrap: wrap; margin-bottom: 12px; }
			.header h2 { margin: 0; overflow-wrap: anywhere; min-width: 0; }
			.cover {
				display: grid;
				grid-template-columns: minmax(0, 1fr) auto;
				gap: 12px;
				align-items: center;
				padding: 12px 0;
				border-bottom: 1px solid var(--divider-color, #ddd);
			}
			.cover:last-child { border-bottom: 0; }
			.name { font-weight: 600; overflow-wrap: anywhere; }
			.state { margin-top: 4px; color: var(--secondary-text-color, #666); font-size: 0.9rem; text-transform: capitalize; }
			.controls { display: flex; gap: 6px; flex-wrap: wrap; justify-content: flex-end; }
			button {
				min-height: 36px;
				padding: 6px 10px;
				border: 1px solid var(--divider-color, #bbb);
				border-radius: 4px;
				background: var(--card-background-color, white);
				color: var(--primary-text-color, #222);
				font: inherit;
				cursor: pointer;
			}
			button:disabled { opacity: 0.5; cursor: default; }
			.position {
				grid-column: 1 / -1;
				display: grid;
				grid-template-columns: auto minmax(80px, 1fr) 3em;
				align-items: center;
				gap: 10px;
				color: var(--secondary-text-color, #666);
				font-size: 0.9rem;
			}
			input[type="range"] { width: 100%; accent-color: var(--primary-color, #03a9f4); }
			.empty { color: var(--secondary-text-color, #666); }
			.error { color: var(--error-color, #db4437); margin-top: 12px; }
		`;
	}

	setConfig(config) {
		this.config = config;
		this.title = config.title || "ERV Covers";
		this.searchValue = config.entityFilter || null;
	}

	get covers() {
		if (!this.hass || !this.hass.states) return [];
		return Object.values(this.hass.states).filter((entity) =>
			entity.entity_id.startsWith("cover.") && (!this.searchValue || entity.entity_id.endsWith(this.searchValue))
		);
	}

	isAdjustable(cover) {
		const position = cover.attributes.current_position;
		return cover.state !== "unavailable" && cover.state !== "unknown"
			&& Number.isFinite(position) && position >= 0 && position <= 100
			&& ((cover.attributes.supported_features || 0) & 4) !== 0;
	}

	render() {
		const covers = this.covers;
		const adjustable = covers.filter((cover) => this.isAdjustable(cover));
		const totalPosition = adjustable.reduce((total, cover) => total + cover.attributes.current_position, 0);
		return html`
			<ha-card>
				<div class="card">
					<div class="header">
						<h2>${this.title}</h2>
						<button
							?disabled=${this.updating || adjustable.length === 0}
							@click=${() => this.equalizeFlow()}
						><ha-icon icon="mdi:equal"></ha-icon> Equalize Flow</button>
					</div>
					${covers.length
						? covers.map((cover) => this.renderCover(cover, totalPosition, adjustable.length))
						: html`<div class="empty">No cover entities ending in ${this.searchValue} found.</div>`}
					${this.error ? html`<div class="error" role="alert">${this.error}</div>` : ""}
				</div>
			</ha-card>
		`;
	}

	renderCover(cover, totalPosition, adjustableCount) {
		const name = cover.attributes.friendly_name || cover.entity_id;
		const adjustable = this.isAdjustable(cover);
		const flow = adjustable ? (totalPosition > 0 ? 100 * cover.attributes.current_position / totalPosition : 0) : null;
		const disabled = this.updating || !adjustable;
		const position = cover.attributes.current_position;

		// @click=${() => this.callCoverService("open_cover", cover.entity_id)}
		// @click=${() => this.callCoverService("close_cover", cover.entity_id)}
		return html`
			<section class="cover">
				<div>
					<div class="name">${name}</div>
					<div class="state">${cover.state}</div>
				</div>
				<div class="controls">
					<button
						aria-label="Maximum flow to ${name}"
						title="Open"
						?disabled=${disabled || flow === 100}
						@click=${() => this.setCoverFlow(cover.entity_id, 100)}
					><ha-icon icon="mdi:arrow-up"></ha-icon></button>
					<button
						aria-label="Stop ${name}"
						title="Stop"
						?disabled=${cover.state !== "opening" && cover.state !== "closing"}
						@click=${() => this.callCoverService("stop_cover", cover.entity_id)}
					><ha-icon icon="mdi:stop"></ha-icon></button>
					<button
						aria-label="Close ${name}"
						title="Close"
						?disabled=${disabled || flow === 0 || adjustableCount < 2}
						@click=${() => this.setCoverFlow(cover.entity_id, 0)}
					><ha-icon icon="mdi:arrow-down"></ha-icon></button>
				</div>
				${adjustable
					? html`
						<label class="position">
							<span>Flow</span>
							<input
								type="range"
								min="0"
								max="100"
								step="1"
								.value=${String(flow ?? 0)}
								?disabled=${this.updating || (adjustableCount === 1 && totalPosition > 0)}
								aria-label="Estimated flow share of ${name}"
								@change=${(event) => this.setCoverFlow(cover.entity_id, event.target.value)}
							/>
							<span>${Math.round(flow)}%</span>
						</label>
												<label class="position">
							<span>Position</span>
							<input
								type="range"
								min="0"
								max="100"
								.value=${String(position ?? 0)}
								aria-label="Position of ${name}"
								@change=${(event) => this.setCoverPosition(cover.entity_id, event.target.value)}
							/>
							<span>${position ?? "--"}%</span>
						</label>
					`
					: ""}
			</section>
		`;
	}

	async callCoverService(service, entityId) {
		try {
			await this.hass.callService("cover", service, { entity_id: entityId });
		} catch (error) {
			this.error = `Unable to control ${entityId}: ${error.message || error}`;
		}
	}

	setCoverPosition(entityId, position) {
		return this.hass.callService("cover", "set_cover_position", {
			entity_id: entityId,
			position: Number(position),
		});
	}


	async setCoverFlow(entityId, flow) {

	}


	async equalizeFlow() {

	}



	getCardSize() {
		return Math.max(2, this.covers.length * 2 + 1);
	}
}

customElements.define("cover-controller-custom-card", CoverControllerCustomCard);
