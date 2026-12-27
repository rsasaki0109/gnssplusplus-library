# Third-party notices

LibGNSS++ is distributed under the MIT License in `LICENSE`. The notices
below cover components under other terms or prior work used by optional
features. They do not change the license of original LibGNSS++ code.

## GICI benchmark boundary

`gici-open` is GPL-3.0 licensed. It is not copied into, linked with, or
distributed as part of LibGNSS++. Competitor reproduction runs it as a
separate program from a separate checkout and evaluates only its exported
NMEA solution. LibGNSS++ implementations may use published mathematical
descriptions and independently written code; GPL source is not ported into
this repository.

## Galileo E1 primary codes

`third_party/galileo-e1-codes/` holds the E1-B and E1-C spreading codes of the
Galileo OS SIS ICD, © European Union. They are not MIT-licensed: the European
Union's terms in `third_party/galileo-e1-codes/TERMS.txt` allow their use free
of charge with the source named, and cannot be licensed on to others. The
European Union has not approved or endorsed LibGNSS++.

## tightly-coupled-gnss-imu-fgo

Some FGO design work is informed by `inuex35/tightly-coupled-gnss-imu-fgo`,
commit `5cbfec443216ccec1350cceb9ae95cdb11ce32b6`, under BSD-3-Clause.

The sequential IMU/GNSS pipeline (`src/algorithms/fgo_tc*.cpp`,
`include/libgnss++/algorithms/fgo_tc.hpp`, `apps/native/gnss_fgo_tc.cpp`) is a
C++ port of `gnss_fgo` (runner, factors, slip, ar, and `batch` with
`examples/run_batch_tc.py` in `fgo_tc_batch*.cpp`) and of its custom GTSAM
factors (`SingleDifferenceDopplerFactorArm` and the GLONASS IFB
double-difference factors in `src/algorithms/fgo_tc_factors.hpp`) at commit
`310f448b1beff783566a7788b6b56654ef1af009`, under the same license:

> Copyright (c) 2026, inuex35
> All rights reserved.
>
> Redistribution and use in source and binary forms, with or without
> modification, are permitted provided that the following conditions are met:
>
> 1. Redistributions of source code must retain the above copyright notice,
> this list of conditions and the following disclaimer.
>
> 2. Redistributions in binary form must reproduce the above copyright notice,
> this list of conditions and the following disclaimer in the documentation
> and/or other materials provided with the distribution.
>
> 3. Neither the name of the copyright holder nor the names of its contributors
> may be used to endorse or promote products derived from this software without
> specific prior written permission.
>
> THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
> AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
> IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
> ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
> LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
> CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
> SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
> INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
> CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
> ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
> POSSIBILITY OF SUCH DAMAGE.

## cssrlib

Some GNSS signal-selection design work is informed by
`inuex35/cssrlib-numba`, commit
`dd90eb079e87a9446021d9d0d20a55f8d51ef26c`, under MIT. The `fgo_tc` front end
(`src/algorithms/fgo_tc_frontend.cpp`: RINEX decoding, signal auto-detection,
base/rover sync, satellite positions, QC) and its LAMBDA search
(`src/algorithms/fgo_tc_ambiguity.cpp`, a port of `mlambda`) follow
`inuex35/cssrlib`, commit `6f7a56caf3e4eb5e8cd6159e8456a785110d8d09`, the
version `tightly-coupled-gnss-imu-fgo` pins, under the same license:

> MIT License
>
> Copyright (c) 2021 Rui Hirokawa
>
> Permission is hereby granted, free of charge, to any person obtaining a copy
> of this software and associated documentation files (the "Software"), to
> deal in the Software without restriction, including without limitation the
> rights to use, copy, modify, merge, publish, distribute, sublicense, and/or
> sell copies of the Software, and to permit persons to whom the Software is
> furnished to do so, subject to the following conditions:
>
> The above copyright notice and this permission notice shall be included in
> all copies or substantial portions of the Software.
>
> THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
> IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
> FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
> AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
> LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
> OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
> SOFTWARE.

## Galileo HAS test data

`tests/test_galileo_has.cpp` embeds the Reed-Solomon decoding example of the
Galileo HAS SIS ICD, Issue 1.0 (May 2022), Annex C (15 encoded pages and the
decoded message), used under the ICD's Annex E authorisation. The HAS decoder
(`src/io/galileo_has.cpp`) is an independent implementation of the ICD; its
decoded values were compared with cssrlib (MIT, see above) but no cssrlib code
is included.

The same test embeds two HAS messages (1.3 kB) decoded from the u-blox X20
recording `drive_0708/gnss_1934.ubx` of
[rtklibexplorer/GNSS_IMU](https://github.com/rtklibexplorer/GNSS_IMU), and
`tests/test_ubx.cpp` and `tests/cli_cases/_support.py` embed nineteen
UBX-RXM-SFRBX frames (1.0 kB) from the same recording, under the BSD 3-Clause
License:

> Copyright (c) 2025, rtklibexplorer
>
> Redistribution and use in source and binary forms, with or without
> modification, are permitted provided that the following conditions are met:
> 1. Redistributions of source code must retain the above copyright notice,
>    this list of conditions and the following disclaimer.
> 2. Redistributions in binary form must reproduce the above copyright notice,
>    this list of conditions and the following disclaimer in the documentation
>    and/or other materials provided with the distribution.
> 3. Neither the name of the copyright holder nor the names of its
>    contributors may be used to endorse or promote products derived from this
>    software without specific prior written permission.
>
> THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
> AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
> IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
> ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
> LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
> CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
> SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
> INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
> CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
> ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
> POSSIBILITY OF SUCH DAMAGE.

The public HAS recordings used for validation (hirokawa/cssrlib-data, MRTKLIB
test data) are not redistributed.

## GTSAM

The optional GTSAM backend links against GTSAM, distributed under the
BSD-3-Clause license. `NhcFactorCalib` in `src/algorithms/fgo_tc_factors.hpp`
is adapted from GTSAM's develop-branch `gtsam/navigation/NhcFactor.h` (commit
`ea29c3220fa152f50957340b203e6d9744ecc7ab`, not in the 4.3.0 release) under
the same license:

> Copyright (c) 2010, Georgia Tech Research Corporation
> Atlanta, Georgia 30332-0415
> All Rights Reserved
>
> Redistribution and use in source and binary forms, with or without
> modification, are permitted provided that the following conditions are met:
>
> 1. Redistributions of source code must retain the above copyright notice,
> this list of conditions and the following disclaimer.
>
> 2. Redistributions in binary form must reproduce the above copyright notice,
> this list of conditions and the following disclaimer in the documentation
> and/or other materials provided with the distribution.
>
> 3. Neither the name of the copyright holder nor the names of its contributors
> may be used to endorse or promote products derived from this software without
> specific prior written permission.
>
> THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
> AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
> IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
> ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
> LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
> CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
> SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
> INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
> CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
> ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
> POSSIBILITY OF SUCH DAMAGE.

Vendored SOFA and Ginan/IERS material retains its own license and notice files
under `third_party/`.
