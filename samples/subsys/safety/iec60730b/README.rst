.. zephyr:code-sample:: safety-test-iec60730b
   :name: Safety test with the IEC60730B library
   :relevant-api: safety_test_api

   Run the NXP IEC60730B HAL_ZEPHYR self tests through the safety_test subsystem.

Overview
********

NXP's IEC60730B safety library has a backend called HAL_ZEPHYR that is
built only on Zephyr APIs. A small glue layer in the library registers each
of its tests with ``safety_test``. This sample never calls the library
directly. Everything goes through the ``safety_test`` API: boot levels,
runtime sweeps, a failure hook and a safe state handler.

The boot tests form a chain. Each one checks something the next relies on:

.. code-block:: none

   EARLY          iec60730b_cpu       core registers
   EARLY          iec60730b_fpu       FPU registers
   EARLY          iec60730b_pc        program counter
   PRE_KERNEL_1   iec60730b_flash     code in flash is intact
   PRE_KERNEL_2   iec60730b_ram       RAM holds data
   POST_KERNEL    iec60730b_wdog      watchdog resets the chip on time
   POST_KERNEL    iec60730b_clock     CTIMER0 runs at the expected rate
   APPLICATION    iec60730b_dio_in    SW2 reads its idle level
   APPLICATION    iec60730b_dio_out   blue LED pin drives and reads back

``iec60730b_stack`` runs only at runtime. It checks the guard words around
the stack of the thread that runs the runtime sweeps.

.. warning::

   HAL_ZEPHYR is not certified against IEC 60730 or any other standard.
   NXP says so in the library. Do not treat this sample as evidence of
   compliance.

Requirements
************

- An ``frdm_mcxn236`` board and a USB cable. Nothing to wire.
- The ``mcux-safety-iec60730b`` module in your west workspace.

Building and running
********************

The flash test compares a CRC of the code against a value built into the
image, so the sample takes two build passes. A script does both, from
anywhere inside the west workspace:

.. code-block:: console

   samples/subsys/safety/iec60730b/scripts/two_pass_build.py            # build only
   samples/subsys/safety/iec60730b/scripts/two_pass_build.py --flash    # build and flash

``--action`` picks what the board does after a critical test fails:

* ``continue`` (default): log the failure and keep running.
* ``reboot``: reboot, and halt after three reboots in a row. ``--strict`` is
  the same.
* ``halt``: stop at once.

``reboot`` and ``halt`` also set :kconfig:option:`CONFIG_SAFETY_TEST_STRICT_CRITICAL`,
so a critical failure can never be waved through. ``-d`` picks the build
directory, ``build`` by default, and ``--help`` lists everything.

The script builds once with the expected CRC set to 0, runs
``scripts/compute_text_crc.py`` on the result, builds again with that value
and checks that the text region did not change. The by hand equivalent is:

.. code-block:: console

   west build -p -b frdm_mcxn236 samples/subsys/safety/iec60730b -d build

   CRC=$(python3 samples/subsys/safety/iec60730b/scripts/compute_text_crc.py \
           --elf build/zephyr/zephyr.elf)

   west build -b frdm_mcxn236 samples/subsys/safety/iec60730b -d build \
           -- -DCONFIG_IEC60730B_SAFETY_TEST_FLASH_CRC=$CRC

   west flash -d build

The expected value lives in ``.rodata`` and the CRC covers only ``.text``,
so the second pass does not change the bytes being checked. After a single
pass the flash test fails with ``-ENODATA`` and is not critical, so the
board still boots.

Open a serial terminal at 115200 8N1.

What you should see
*******************

.. code-block:: none

   safety_test IEC60730B demo (HAL_ZEPHYR)
   reset cause: reset pin (then the watchdog test's reset)
   boot results:
     name               category  level         result     err         time
     iec60730b_cpu      CPU       EARLY         PASS         0         0 us
     ...
   boot summary: 10 total, 9 passed, 0 failed, 0 skipped, 1 not run
   boot chain: PASS
   cycle 1: 10 visited, 9 passed, 0 failed, 1 skipped

Every power on boots twice
   After any reset that is not a watchdog reset, the watchdog test arms the
   WWDT and waits for it to reset the chip. The second boot checks how long
   that took against CTIMER0. You see the banner once, after the second
   boot. The first boot keeps its reset cause in ``__noinit`` RAM, so the
   reset cause line names the reset that started the double boot, such as
   ``reset pin`` for the reset button, and marks the watchdog test's own
   reset after it. A line reading only ``watchdog`` is a watchdog reset the
   test did not cause.

One test is not run at boot
   ``iec60730b_stack`` is a runtime only test.

One test is skipped at runtime
   ``iec60730b_wdog`` resets the chip, so it only runs at boot.

EARLY tests show 0 us
   They run before the system timer starts, so there is nothing to time
   them with.

Try it
******

1. Power the board and watch the double boot. The green LED comes on when
   the boot chain passes.
2. Hold SW2. ``iec60730b_dio_in`` fails on the next sweep. It is not
   critical, so the board carries on, and the red LED stays on. Release the
   button and the test passes again.
3. Press SW3. The sample overwrites the guard word just below the runtime
   thread's stack. ``iec60730b_stack`` fails on that sweep, which is a
   critical failure. In the default build the safe state handler continues,
   and the test keeps failing until the next reset.
4. Rebuild with ``--strict`` and press SW3 again. The board reboots. The
   guards are written fresh at boot, so the new boot passes and logs
   ``previous boot entered the safe state``.

The safe state handler allows three reboots in a row before it halts
instead, so a fault that survives a reboot cannot loop forever.

Failures that bypass the safe state
***********************************

- If the CPU register test finds a bad stack pointer, HAL_ZEPHYR stops with
  interrupts disabled. Nothing is logged and the board hangs.
- If the watchdog never fires, the first boot waits forever.
- A hardware fault inside a test goes to Zephyr's fatal error handler, not
  to the safe state.
