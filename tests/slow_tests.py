"""AW_FAST=1 skips the tests marked @slow, the longest ones of the suite (more than
half of its running time). CI sets it to save minutes; run without it before a commit."""

import os
import unittest

slow = unittest.skipIf(os.environ.get("AW_FAST") == "1", "slow (AW_FAST=1)")
