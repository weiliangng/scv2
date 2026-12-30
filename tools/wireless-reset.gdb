# Black Magic's vRun resets and returns T05 while reset-vector catch is enabled.
# Send it synchronously instead of `starti`, which produces asynchronous MI
# running/stopped events inside Cortex-Debug's launch command pipeline.
monitor vector_catch enable reset
maintenance packet vRun;
maintenance flush register-cache
maintenance flush dcache
if (((unsigned long)$pc & 0xfffffffe) != (*(unsigned int *)0x08000004 & 0xfffffffe))
  echo ERROR: target did not stop at its flash reset vector; debug startup aborted.\n
  quit 1
end
monitor vector_catch disable reset
