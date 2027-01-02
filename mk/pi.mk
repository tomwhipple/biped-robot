##@ The biped's Pi (pi/): these act on PI_HOST over ssh; pi/ is copied to ~/PI_DIR first
## PI_HOST=host      the Pi (default biped.local); user@host works too
## PI_DIR=dir        where pi/ lands on the Pi, under the login's home (default biped)
## PI_SSH="ssh ..."  the ssh command and its options (default ssh), e.g. PI_SSH='ssh -i ~/.ssh/biped_ed25519 -o IdentitiesOnly=yes'
## ZENOH_DEB=path    the reviewed libzenohc .deb on this machine, for pi-setup
## ALLOW_DIRTY=1     pi-deploy: allow a bipedd built from a dirty tree (default 0: refused)
.PHONY: pi-sync pi-setup pi-check pi-deploy pi-deploy-dry-run pi-deployed

PI_HOST ?= biped.local
PI_DIR ?= biped
PI_SSH ?= ssh

# By checksum, without the times: an unchanged file stays as it is on the Pi.
PI_RSYNC = rsync -rlpc --exclude __pycache__ -e '$(PI_SSH)'

pi-sync: ## copy pi/ to PI_HOST:PI_DIR/pi by checksum (files there that pi/ lacks are removed)
	$(PI_SSH) $(PI_HOST) 'mkdir -p $(PI_DIR)/pi'
	$(PI_RSYNC) --delete pi/ $(PI_HOST):$(PI_DIR)/pi/

pi-setup: pi-sync ## set the Pi up from pi/: header UART, journal on the SD card, clock from the lab server, bus libraries; checks the Wi-Fi profile, changing nothing about it; idempotent (ZENOH_DEB=<.deb> copies that file over and installs it once its sha256 is the pinned one); the UART takes effect at the next boot
ifneq ($(ZENOH_DEB),)
	$(PI_SSH) $(PI_HOST) 'mkdir -p $(PI_DIR)/debs'
	$(PI_RSYNC) '$(ZENOH_DEB)' $(PI_HOST):$(PI_DIR)/debs/
	$(PI_SSH) $(PI_HOST) 'ZENOH_DEB=$(PI_DIR)/debs/$(notdir $(ZENOH_DEB)) sh $(PI_DIR)/pi/setup.sh'
else
	$(PI_SSH) $(PI_HOST) 'sh $(PI_DIR)/pi/setup.sh'
endif

pi-check: ## what the Pi has, changing nothing on it: each pi/ script's --check, piped over ssh (exit status 1 if any item is not set up)
	@rc=0; sum=; for s in uart journal time buslibs wifi; do \
	  echo "== board-$$s"; \
	  if $(PI_SSH) $(PI_HOST) 'sh -s -- --check' < pi/board-$$s.sh; then sum="$$sum $$s ok,"; \
	  else sum="$$sum $$s NOT set up,"; rc=1; fi; \
	done; echo "pi-check:$${sum%,}"; exit $$rc

# bipedd on the Pi (`make deploy` is the policy's, into the firmware: mk/firmware.mk). The Pi compiles
# nothing: pi/deploy-send.sh cross-builds bipedd here (make cross-build), refuses a dirty tree unless
# ALLOW_DIRTY=1, sends pi/, then bipedd, then its manifest, and runs pi/deploy.sh on the Pi, which
# installs (sudo there) and (re)starts bipedd once ldd resolves libzenohc.so to /usr/lib/libzenohc.so.
ALLOW_DIRTY ?= 0
DEPLOY_ENV = PI_HOST='$(PI_HOST)' PI_DIR='$(PI_DIR)' PI_SSH='$(PI_SSH)' ROBO_CONTROL_DIR='$(ROBO_CONTROL_DIR)' \
  ALLOW_DIRTY='$(ALLOW_DIRTY)' DEPLOY_OUT='$(CROSS_OUT)' JOBS='$(CROSS_JOBS)'

pi-deploy: $(_bipedd_env) ## cross-build bipedd here, send it with its manifest and pi/ to PI_HOST, install it there (pi/deploy.sh: the program, its units, /etc/biped.conf only when missing, the low-battery halt units) and (re)start it; nothing is compiled on the Pi (ALLOW_DIRTY=1: allow a dirty tree)
	$(DEPLOY_ENV) sh pi/deploy-send.sh

pi-deploy-dry-run: ## print what `make pi-deploy` would run, run nothing (no docker, no rsync, no ssh)
	DEPLOY_DRY_RUN=1 $(DEPLOY_ENV) sh pi/deploy-send.sh

# pi/deployed.sh runs on the Pi, piped, changing nothing; this checkout's HEAD, dirty flag, unit hashes
# and the libzenohc pin go with it.
pi-deployed: ## what PI_HOST runs against this checkout: the deployed commits, whether the program and units are this checkout's, bipedd's and the halt units' state, the board address; exit 0 only when the Pi runs this checkout's build
	@want=$$(sh pi/cross/cross.sh biped-commit) && dirty=$$(sh pi/cross/cross.sh biped-dirty) && \
	units=$$(cd pi && sha256sum bipedd.service biped-halt.path biped-halt.service | awk '{ printf "%s=%s ", $$2, $$1 }') && \
	zpin=$$(awk '$$1 == "lib" { print $$2, $$3; exit }' pi/zenoh-lib.pins) && \
	$(PI_SSH) $(PI_HOST) "WANT_COMMIT=$$want WANT_DIRTY=$$dirty WANT_UNITS='$$units' ZLIB_PIN='$$zpin' sh -s" < pi/deployed.sh
