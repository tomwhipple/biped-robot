##@ The biped's Pi (pi/): these act on PI_HOST over ssh; pi/ is copied to ~/PI_DIR first
## PI_HOST=host      the Pi (default biped.local); user@host works too
## PI_DIR=dir        where pi/ lands on the Pi, under the login's home (default biped)
## PI_SSH="ssh ..."  the ssh command and its options (default ssh), e.g. PI_SSH='ssh -i ~/.ssh/biped_ed25519 -o IdentitiesOnly=yes'
## ZENOH_DEB=path    the reviewed libzenohc .deb on this machine, for pi-setup
.PHONY: pi-sync pi-setup pi-check

PI_HOST ?= biped.local
PI_DIR ?= biped
PI_SSH ?= ssh

# By checksum, without the times: an unchanged file stays as it is on the Pi.
PI_RSYNC = rsync -rlpc --exclude __pycache__ -e '$(PI_SSH)'

pi-sync: ## copy pi/ to PI_HOST:PI_DIR/pi by checksum (files there that pi/ lacks are removed)
	$(PI_SSH) $(PI_HOST) 'mkdir -p $(PI_DIR)/pi'
	$(PI_RSYNC) --delete pi/ $(PI_HOST):$(PI_DIR)/pi/

pi-setup: pi-sync ## set the Pi up from pi/: header UART, journal on the SD card, clock from the lab server, bus libraries; idempotent (ZENOH_DEB=<.deb> copies that file over and installs it once its sha256 is the pinned one); the UART takes effect at the next boot
ifneq ($(ZENOH_DEB),)
	$(PI_SSH) $(PI_HOST) 'mkdir -p $(PI_DIR)/debs'
	$(PI_RSYNC) '$(ZENOH_DEB)' $(PI_HOST):$(PI_DIR)/debs/
	$(PI_SSH) $(PI_HOST) 'ZENOH_DEB=$(PI_DIR)/debs/$(notdir $(ZENOH_DEB)) sh $(PI_DIR)/pi/setup.sh'
else
	$(PI_SSH) $(PI_HOST) 'sh $(PI_DIR)/pi/setup.sh'
endif

pi-check: ## what the Pi has, changing nothing on it: each pi/ script's --check, piped over ssh (exit status 1 if any item is not set up)
	@rc=0; sum=; for s in uart journal time buslibs; do \
	  echo "== board-$$s"; \
	  if $(PI_SSH) $(PI_HOST) 'sh -s -- --check' < pi/board-$$s.sh; then sum="$$sum $$s ok,"; \
	  else sum="$$sum $$s NOT set up,"; rc=1; fi; \
	done; echo "pi-check:$${sum%,}"; exit $$rc
