# TCD1304 Sensor with Linear Response and 16 Bit Differential ADC

<p align="center">
<img src="Images/TCD1304_socialmedia_preview4.jpg" width="75%">
</p>
<br>

By [Dr M. C. Nelson](https://github.com/drmcnelson/TCD1304-Sensor-Device-with-Linear-Response-and-16-Bit-Differential-ADC),  [Copyright 2020-2026, Patent Pending](LICENSE)

> **Important Build Note:** To ensure performance and alignment with the validated hardware and firmware, please build only from the **[Original Repository](https://github.com/drmcnelson/TCD1304-Sensor-Device-with-Linear-Response-and-16-Bit-Differential-ADC)**. 
>
>  For technical assistance including obtaining, building or using your boards, or commercial inquiries, please contact me. I do my best to answer emails as volume allows.

<br>

## Introduction

This repository provides a well characterized, radiometric linear CCD detector system for scientific spectroscopy and imaging, in open source hardware, firmware and software. The instrument achieves better than commercial grade performance metrics with &lt;0.05% INL to 1.0V, readout noise 40e<sup>&minus;</sup>, and deterministic residual charge clearance to below noise (effectively 0 lag).
Supporting data are provided here along with a complete set of fab files, source codes, detailed instructions and description of design principles and methodology.

**This update** expands the metrics of the TCD1304 sensor system and measurement methodology relative to the original version. Some of the important results are (a) that the native output swing of the detector is about 1.8V - from its DC level of 2.5V down to one diode drop above ground - with high linearity holding over the larger part of this range and without blooming. (b) stable conversion gain of ~50e<sup>&minus;</sup>/mV with master clock periods from 0.4 to 1&mu;s and (c) read/dark noise 40-42e<sup>&minus;</sup>, (one extra e<sup>&minus;</sup> per &mu;s increase in the pixel clock period). 

**Background:** This offering follows from an effort to delineate and address well known and less well known behaviors of linear CCD detectors and spectrometers, produce a definitive design that addresses all of these issues, and make it publicly available as a GitHub repository.  Our initial design - in achieving some degree of electrical transparency - allowed us to study the sensor from a device physics point of view, which then further informed our electrical design and operation of the device. The present update is the "roll-up" with improvements in operating range and performance metrics.

**Open Science:** In offering this work on GitHub, we are hopefully contributing to Open Science and enabling access to affordable high-end instruments. An important part of this posting is the inclusion of verifiable metrics and supporting data. Users should insist on seeing real metrics whether buying commercially or adapting designs found online.
Developing and posting serious yet affordable designs with verifiable metrics and data, and insisting on seeing them, also serves as rebuttal to the offerings and practices of some vendors in the extractive market in scientific instruments. We have several more in the works.

**This README** covers five areas (after this introduction): (1) Performance metrics including linearity, methodology and comparisons to a commercial option and to a back thinned sensor. (2) Repository contents, a high level description of the hardware and software and how to source and work with the hardware, firmware, and Python client software tools. (3) Spectrometer optics and construction of the instrument used for testing. (4) The electrical, firmware and software design, and issues that need to be understood and addressed in designing for a scientific application using a CCD sensor. (5) A more in-depth discussion of CCD operation, residual charge transfer, ADC internals and CCD-ADC interactions, and our techniques for residual charge clearance and virtual buffering.  A user command reference is provided in the appendix.

**A preview:** Emission spectrum of a compact fluorescent lamp (CFL) recorded with the radiometric sensor system described below (main trace: 0.013 s; inset: 0.039 s). Sharp lines sit on a flat baseline with no discernible blooming or tailing, and the inset resolves the Hg doublet (~577/579 nm) with a clean return to baseline between features.

<div align="center">
      <img src="Images/CFL_Gain4_0.04sec_0.10sec_PLM_CLK4e-07sec_N110.notsatwithinset.jpg" width="50%"><br>
      <p align="center" style="margin-left:5em;margin-right:5em">
      <b>CFL emission spectrum from the radiometric TCD1304 system (0.013 s main, 0.039 s inset) with flat baseline and no discernible blooming; Hg doublet (~577/579 nm) resolved back to baseline.
      </p>
</div>
<br>

---

## Configuration


<div align="center">
      <img src="Images/TCD1304_sensor_top_bottom_grey.jpg" width="70%"><br>
      <img src="Images/TCD1304_sensor_system_photo_p600.jpg" width="45%"><br>
      <p align="center" style="margin-left:5em;margin-right:5em">The radiometric sensor system hardware comprising <b>sensor board</b> with detector, AFE, ADC, and gate drivers, <b>controller board</b> hosting a Teensy 4.0 (i.MX RT1062) with pins for trigger, sync, dio and analog input, <b>ribbon cable</b> for SPI readout, controls and V<sub>D</sub>, and <b>two-wire 5V power</b> cable. The host computer interfaces to the controller and powers the system over USB.</p>
</div>

<br>


<div style="max-width: 80%; margin: 0 auto;">
<table width="80%" style="border-collapse: collapse; line-height: 1.4;">
  <thead>
    <tr>
      <th style="padding: 0.4em 0.75em;">Parameter</th>
      <th style="padding: 0.4em 0.75em;">Value</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td style="padding: 0.4em 0.75em;">Sensor</td>
      <td style="padding: 0.4em 0.75em;">Toshiba TCD1304 linear CCD (3648 pixels, 7 &times; 200 &mu;m)</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Controller</td>
      <td style="padding: 0.4em 0.75em;">Teensy 4.0 / 4.1 (NXP i.MX RT1062, ARM Cortex-M7, 600 MHz, 480 Mbps USB)</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Analog Front-End (AFE)</td>
      <td style="padding: 0.4em 0.75em;">All-differential signal path, 225 V/&mu;s slew, 40 ns settling time, 3.1 nV/&radic;Hz noise (~1 LSB)</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Digitization</td>
      <td style="padding: 0.4em 0.75em;">16-bit, 1 MSPS differential ADC</td>
    </tr>
	<tr>
      <td style="padding: 0.4em 0.75em;">Gate drivers</td>
      <td style="padding: 0.4em 0.75em;">3&times; level-translated CCD drive (50 mA each: ICG, SH, CLK), ~50 ns SH rise time</td>
    </tr>
     <tr>
      <td style="padding: 0.4em 0.75em;">Interconnect</td>
      <td style="padding: 0.4em 0.75em;">2&times;10 IDC ribbon (SPI, logic, VD at 1.7&ndash;5.5 V)</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Operating modes</td>
      <td style="padding: 0.4em 0.75em;">Clocked frames, triggered frames, triggered clocked frames</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Acquisition timing</td>
      <td style="padding: 0.4em 0.75em;">Exposure interval, frame interval, clock interval;<br>minimum exposure 6 &mu;s</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Host interface</td>
      <td style="padding: 0.4em 0.75em;">USB Virtual Serial/COM (480 Mbps)</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Firmware</td>
      <td style="padding: 0.4em 0.75em;">Header-only C++ library and Arduino CLI sketch with binary and ASCII transfers</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Auxiliary interfaces</td>
      <td style="padding: 0.4em 0.75em;">Trigger in, sync out, digital I/O, analog input</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Host software</td>
      <td style="padding: 0.4em 0.75em;">Python library and CLI/real-time plotting client; separate offline library for 2-D/3-D plots and histograms</td>
    </tr>
  </tbody>
</table>
</div>

<br>



---

## Performance metrics

The following table lists key performance metrics for the radiometric CCD sensor device. These are measured using established methodologies based on the photon transfer curve (PTC). Data for additional clock settings appears near the end of this section. INL metrics are scaled to the full scale output swing of the sensor (1.8V).

<div style="max-width: 80%; margin: 0 auto;">
<table width="80%" style="border-collapse: collapse; line-height: 1.4;">
  <thead>
    <tr>
      <th colspan="3" style="padding: 0.4em 0.75em;">Verified Performance Metrics of the Linear CCD System</th>
    </tr>
    <tr>
      <th style="padding: 0.4em 0.75em;">Metric</th>
      <th style="padding: 0.4em 0.75em;">MCLK 0.4&mu;s</th>
      <th style="padding: 0.4em 0.75em;">MCLK 1.0&mu;s</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td style="padding: 0.4em 0.75em;">Core range linearity (up to 1V)</td>
      <td style="padding: 0.4em 0.75em;">&lt; 0.05% INL</td>
      <td style="padding: 0.4em 0.75em;">&lt; 0.05% INL</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Maximum swing (floating node limit)</td>
      <td style="padding: 0.4em 0.75em;">1.8 V</td>
      <td style="padding: 0.4em 0.75em;">1.8 V</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Conversion Gain, central</td>
      <td style="padding: 0.4em 0.75em;">48.6 e<sup>&minus;</sup>/mV</td>
      <td style="padding: 0.4em 0.75em;">48.5 e<sup>&minus;</sup>/mV</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Read Noise, central</td>
      <td style="padding: 0.4em 0.75em;">40.1 e<sup>&minus;</sup></td>
      <td style="padding: 0.4em 0.75em;">42.5 e<sup>&minus;</sup></td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Conversion Gain, med std</td>
      <td style="padding: 0.4em 0.75em;">48.2 &plusmn; 3.1 e<sup>&minus;</sup>/mV</td>
      <td style="padding: 0.4em 0.75em;">48.0 &plusmn; 3.1 e<sup>&minus;</sup>/mV</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Read Noise, med std</td>
      <td style="padding: 0.4em 0.75em;">39.8 &plusmn; 2.7 e<sup>&minus;</sup> (std:2.7 e<sup>&minus;</sup>)</td>
      <td style="padding: 0.4em 0.75em;">42.2 &plusmn; 3.0 e<sup>&minus;</sup> (std:3.0 e<sup>&minus;</sup>)</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Electrical Noise</td>
      <td style="padding: 0.4em 0.75em;">&lt; 14&mu;V (1 LSB)</td>
      <td style="padding: 0.4em 0.75em;">&lt; 14&mu;V (1 LSB)</td>
    </tr>
    <tr>
      <td style="padding: 0.4em 0.75em;">Lag</td>
      <td style="padding: 0.4em 0.75em;">&lt; dark noise (~0)</td>
      <td style="padding: 0.4em 0.75em;">&lt; dark noise (~0)</td>
    </tr>
  </tbody>
</table>
</div>
<br>

### Integral Non-Linearity

The following two figures show integral nonlinearity (INL) versus voltage referenced to the detector output (AFE input). The system achieves better than  0.2% INL to 1.1V. Expanding the range in the second figure, we see better than 0.05% INL over the range up to 1V.  The up-turn at low intensity is consistent with the pedestal seen in PTC means, which may be trapping as will be explained. The high linearity regime is consistent with a photodiode detector. The roll-off at high intensity occurs as the output swings toward one diode drop above ground.

<br>
<div align="center">
      <img src="Images/PTC_Gain2_16.73C_0.052sec_CLK1e-06sec_N810.GlblINLall_SensorFS.jpg" width="50%"><br>
      <img src="Images/PTC_Gain2_16.73C_0.052sec_CLK1e-06sec_N810.GlblINL_SensorFS.jpg" width="45%"><br>
      <p align="center" style="margin-left:5em;margin-right:5em"><b>Integral non-linearity (INL) versus voltage output swing of the CCD detector.</b>  INL is scaled to the 1.8V full scale swing of the detector.
      </p>
</div>
<br>

### Detector gain (e<sup>&minus;</sup>/mV) and read noise (e<sup>&minus;</sup>)

#### Methodology - the photon transfer curve

The detector provides a voltage output for each pixel, corresponding to the number of electrons integrated over an exposure time. Sensor performance metrics include the gain factor <em>K</em> [e<sup>&minus;</sup>/V] and read noise &sigma;<sub>e,read</sub>[e<sup>&minus;</sup>].  The photon transfer curve takes advantage of the fact that when counting in the shot-noise regime, the variance &sigma;<sub>e</sub><sup>2</sup> and mean &mu;<sub>e</sub> obey discrete photon/charge statistics, i.e. &sigma;<sub>e</sub><sup>2</sup> = &mu;<sub>e</sub>.  In units of voltage and including an offset for noise, we have

<div align="center">&sigma;<sub>v</sub><sup>2</sup> = &sigma;<sub>v,read</sub><sup>2</sup> + &mu;<sub>v</sub>/<em>K</em></div>

Putting this into practice, we record the output of the sensor N times, over each in a series of exposures or incident intensities, calculate means and variances, and obtain gain <em>K</em> from the slope in the linear region and read-noise &sigma;<sub>e,read</sub> from the floor.

For the PTC measurements presented here, the source is a stabilized incandescent lamp operating at about 90mW.  Raw data comprise N frames collected at each of a series in exposure time. Means are calculated for each pixel at each exposure time. Variances are calculated at each exposure after pairwise subtraction.  This was repeated for each of four master clock speed settings, 0.4, 0.6, 0.8 and 1.0 &mu;s.

<div style="margin-left:2em;margin-right:2em">
<i>See Janesick, et al,"CCD Charge Collection Efficiency And The Photon Transfer Technique", Proc. SPIE 0570, Solid-State Imaging Arrays, (11 Dec 1985); https://doi.org/10.1117/12.950297</i>
</div>

#### Median gain and read noise

The following illustrates a measurement of global **gain**  and **read noise** using the median of the means and the median of the variances across the array at each exposure, in this instance with master clock period 0.4&mu;secs.  A table of results obtained at four master clock speeds appears at the end of this section.

The first of the following figures shows variances and means versus exposure time. Notice that the device exhibits a ceiling at 1.8V and means vs exposure appears linear over a large part of that range. The variance collapses where the means begin to deviate from linear.  With the very large headroom afforded by this circuit, it seems most likely that the gain compression originates in the detector's output circuit, typically comprising a floating node and NMOS follower  The 1.8V ceiling happens to correspond to the output swinging to one diode drop above ground, and there is no blooming observed in spectra as they approach this intensity.  Thus it appears that our circuit is transparent to the sensor, and we are seeing the native behaviors of the silicon.

The second figure shows variance graphed against means. Gain is obtained from the slope in the region where the curve is linear. Read noise is obtained from the floor in variance, which is most easily read from the first graph. 

<div align="center">
      <img src="Images/PTC_Gain2_16.73C_0.052sec_CLK4e-07sec_N810.means.jpg" width="50%"><br>
      <img src="Images/PTC_Gain2_16.73C_0.052sec_CLK4e-07sec_N810.globalptc.jpg" width="50%"><br>
      <p align="center" style="margin-left:5em;margin-right:5em">Mean intensity and variance versus exposure time, and variance versus mean. The slope of the latter measures the conversion gain factor. The floor in variance gives us the read noise.</p>
</div>
<br>

#### Gain and read noise uniformity

The following show pixel gain and noise uniformity over the detector array as histograms, obtained by application of the above method pixel by pixel. We see tight, nearly symmetrical distributions with gain 48&plusmn;3 e<sup>&minus;</sup>/mV and read noise 39&plusmn;3 e<sup>&minus;</sup>.  (Note that the text reports the median of the read noise distribution.)

<div align="center">
      <img src="Images/PTC_Gain2_16.73C_0.052sec_CLK4e-07sec_N810.gain_hist.jpg" width="50%"><br>
      <img src="Images/PTC_Gain2_16.73C_0.052sec_CLK4e-07sec_N810.noise_hist.jpg" width="50%"><br>
      <p align="center" style="margin-left:5em;margin-right:5em">Gain and read noise histograms for the sensor array.</p>
</div>
<br>

### Gain and read noise with clock speed

The following table summarizes gain and read noise from pixel histograms and detector medians at four clock periods (MCLK from 0.4 &mu;s to 1.0 &mu;s).  Aside we note that the TCD1304 shift register is a four cycle type, the next pixel appears at every fourth cycle of the master clock.

In both the pixel and median methods, read noise increases with clock period while gains remain essentially constant. We can therefore infer that the readout noise originates in the sensor, due either to longer dwell time on the sense node and output stage or at each position in the charge shift register. The stability of the gain across clock speeds is consistent with response being insensitive to line shape and the excess slew and rapid settling time built into our AFE and ADC.

<div style="max-width: 80%; margin: 0 auto;">
<table>
  <thead>
    <tr>
      <th><code>MCLK</code> Period (&mu;s)</th>
      <th>Pixel Dwell (&mu;s)</th>
      <th>Hist <em>K</em> (e<sup>&minus;</sup>/mV)</th>
      <th>Hist &sigma;<sub>read</sub> (e<sup>&minus;</sup>)</th>
      <th>Global <em>K</em> (e<sup>&minus;</sup>/mV)</th>
      <th>Global &sigma;<sub>read</sub> (e<sup>&minus;</sup>)</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>0.4</td>
      <td>1.6</td>
      <td>48.22&plusmn;3.10</td>
      <td>39.82&plusmn;2.72</td>
      <td>48.55</td>
      <td>40.05</td>
    </tr>
    <tr>
      <td>0.6</td>
      <td>2.4</td>
      <td>47.48&plusmn;3.33</td>
      <td>40.10&plusmn;3.07</td>
      <td>47.88</td>
      <td>40.41</td>
    </tr>
    <tr>
      <td>0.8</td>
      <td>3.2</td>
      <td>48.09&plusmn;3.06</td>
      <td>41.78&plusmn;2.91</td>
      <td>48.53</td>
      <td>41.99</td>
    </tr>
    <tr>
      <td>1.0</td>
      <td>4.0</td>
      <td>48.03&plusmn;3.09</td>
      <td>42.20&plusmn;3.00</td>
      <td>48.46</td>
      <td>42.50</td>
    </tr>
  </tbody>
</table>
</div>

<br>
<div align="center">
      <img src="Images/NoiseVsDwell.noise.jpg" width="50%"><br>
      <p align="center" style="margin-left:5em;margin-right:5em">Median gain and noise versus clock period.  Noise increases with clock period.</p>
</div>

### Residual charge clearance

The following figures show spectra for an LED followed immediately by a same length exposure with the LED turned off; first with two intensities levels of the LED and two assertions of the shift gate prior to the off exposure, and then after repeated assertions to aggressively clear the residual charge to dark noise.

<div align="center">
      <img src="Images/GreenLED_OnOff_2pulses_10usec_260419.jpg" width="60%"><br>
      <img src="Images/GreenLED_OnOff_20pulses_10usec_260419.jpg" width="40%"><br>
      <p align="center" style="margin-left:5em;margin-right:5em">LED on (blue) and residual charge spectra (orange), 2, 2, and 20 clearing pulses.  Trapped charges are cleared by idling the shift gate at 10usec intervals.</p>
</div>

  The spacing in time, drive current and voltage of the clearing pulses follow a quantitative model which we describe in the section [Residual Charge Effects and Mitigation](#residual-charge-effects-and-mitigation).

<div align="center">
<img src="Images/ResidualElectronsVsPulses_CLK1.0usec_Period10usec_20_abbreviated.jpg" width="65%">
<p align="center" style="margin-left:5em;margin-right:5em">
Residual charge (ghosting) as a function of number shift pulses with fit to our model.
</p>
</div>


### Spectral response

Quantum efficiency for a silicon CCD generally cuts off at ~340 nm due to the glass window and rolls off from above ~600–700 nm to 1100nm as the optical penetration depth &delta; = 1/&alpha; increases approaching the silicon absorption edge at 1107nm (QE(&lambda;) &prop; 1 &minus; exp[&minus;&alpha;(&lambda;) t<sub>eff</sub>]).

Below are (a) the relative spectral response from the TCD1304DG datasheet, (b) representative quantum efficiency curves for backside-illuminated silicon CCDs from Janesick (1987, Fig. 14), and (c) transmittance of an uncoated 0.5 mm borosilicate window (refractiveindex.net). The datasheet curve stops at 400 nm, though usable response extends into the near-UV toward the window cutoff; third-party modifications (window removal or scintillator/lumogen coatings) have been used to reach below 200 nm.

<div align="center">
      <img src="Images/Response_a_ToshibaDatasheet.jpg" width="40%"><br>
      <img src="Images/Response_b_Janesick1987-fig14.jpg" width="40%"><br>
      <img src="Images/Response_c_borosilicate_0p5mm_transmittance.jpg" width="40%"><br>
      <p align="center" style="margin-left:5em;margin-right:5em">(a) Relative response from the TCD1304 datasheet. (b) QE of three backside-illuminated CCD surface structures (Janesick, Fig. 14). (c) External transmittance of a 0.5 mm borosilicate glass window.</p>
</div>

<br>

--- 

### Comparisons

#### Comparison to a widely used commercial spectrometer

Here we compare the performance of our radiometric linear CCD system and the spectrometer described [here](#spectrometer-design-and-construction) with a commercial spectrometer identified by Ocean Optics support as a USB2000+. Though obsoleted, we find a large literature footprint for the USB2000+ with some 5,180 mentions in OpenAlex. For complete transparency, we purchased the USB2000+ as  a used instrument from Spectrophoton on Ebay.

The following figure compares simple CFL spectra, (a) the new radiometric linear CCD instrument (averaged N=50), and (b) the USB2000+ (averaged N=100).  In the new instrument, notice the unattenuated heights of the sharp lines, the return to baseline and that the baseline is flat and zero throughout the spectrum. 

<div align="center">
      <img src="Images/Comparison_CFLspectra.jpg" width="90%"><br>
      <p align="center" style="margin-left:5em;margin-right:5em">CFL spectra recorded with (a) the new radiometric instrument and (b) the commercial instrument. In the new instrument, narrow spectral lines are unattenuated and return cleanly to the 0.00 V baseline.
      </p>
</div>

Graphing the peak heights versus exposure time, we can see that the new instrument is linear over nearly its entire range and we are able to resolve and track the weak but sharp line at 577nm.  The lower intensity lines demonstrate trapping effects associated with effective residual charge clearance that otherwise may be hidden by carry-over. (See the sections [Residual Charge Effects ...](#residual-charge-effects-and-mitigation) and [Metrology and residual charge clearance](#metrology-and-residual-charge-clearance))

<div align="center">
      <img src="Images/ComparisonG4_CFLlinearity.jpg" width="90%"><br>
      <p align="center" style="margin-left:5em;margin-right:5em">Peak height versus exposure time for (a) the new radiometric instrument and (b) the commercial instrument. The new instrument (a) tracks linearly to near saturation with roll-off at the same voltage (~1.7–1.75 V) across all spectral lines. Strong residual charge clearance in (a) reveals charge trapping effects at low intensity, which are otherwise masked by image lag.</p>
</div>

Keeping in mind the flicker associated with a CFL, here we graph linear residuals (INL).  We can see that the INL in the new radiometric sensor follows a single tight cluster and shows better linearity, albeit with some noise due to the CFL.

<div align="center">
      <img src="Images/ComparisonG2_CFLresiduals.jpg" width="90%"><br>
      <p align="center" style="margin-left:5em;margin-right:5em">Qualitative response and linearity from CFL data for (a) the new instrument (averaged, N=50) compared to (b) the commercial USB2000+ (averaged,N=100). CFL flicker contributes noise.
      </p>
</div>

<div style="margin-left:2em;margin-right:2em">
<i>Aside, there is a canard in marketing commercial instruments that linearity can be corrected by applying a single polynomial across the detector array.  Quite obviously, that would not be valid if the instrument's response varies with line shape. The subsequent canard that only absorption linearity matters, is left for the homework.
</i>
</div>

#### Comparison to a back thinned sensor

The following table compares performance metrics and other aspects of the new radiometric linear CCD system to a back thinned "scientific" sensor.  The sensors differ in cost by a factor 50 to 100. The principle advantage of the back thinned sensor is the larger full well capacity. In other metrics our implementation of the TCD1304DG is at least comparable, except for linearity where we enjoy a ten fold advantage.  For most use cases, the TCD1304DG as implemented here may be a far better return on investment.

<table>
  <thead>
    <tr>
      <th align="left"><strong>Aspect</strong></th>
      <th align="left"><strong>TCD1304 System<br> (0.4 &mu;s, Gain 2)</strong></th>
      <th align="left"><strong>Back thinned<br> (c.f., S11155 / S13256)</strong></th>
      <th align="left"><strong>Comments</strong></th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td><strong>Pixel Size, Number</strong></td>
      <td>7 &times; 200 &mu;m, 3648 pixels</td>
      <td>14 &times; 500 &mu;m, 2048 </td>
      <td>Better spatial resolution in the TCD1304</td>
    </tr>
    <tr>
      <td><strong>Conversion Gain</strong></td>
      <td>48.2 e<sup>&minus;</sup>/mV</td>
      <td>100–250 e<sup>&minus;</sup>/mV </td>
      <td>Better amplitude precision</td>
    </tr>
    <tr>
      <td><strong>Readout Noise</strong></td>
      <td>39.8 e<sup>&minus;</sup> (RT)</td>
      <td>30 e<sup>&minus;</sup> (cooled)</td>
      <td>Comparable readout noise</td>
    </tr>
    <tr>
      <td><strong>Gain Uniformity (PRNU)</strong></td>
      <td>&plusmn;2.5% </td>
      <td>&plusmn;3% typical, &plusmn;10% max</td>
      <td>Similar gain uniformity</td>
    </tr>
    <tr>
      <td><strong>Core Linearity (INL)</strong></td>
      <td>&lt; 0.05%, to 1.0 V<br> &lt; 0.20% to 1.1 V</td>
      <td>&plusmn;3% (typical)</td>
      <td>Ten times better INL in our implementation</td>
    </tr>
    <tr>
      <td><strong>Charge Clearing / Lag</strong></td>
      <td>0 (&lt;dark-noise)</td>
      <td>0.1% typical image lag (1% max)</td>
      <td>Deterministic clearing in our implementation</td>
    </tr>
    <tr>
      <td><strong>Spectral Range</strong></td>
      <td>350-1100nm<br>Max at 540nm,</td>
      <td>200-1100nm<br>Max at 760nm<br>Etaloning below 400nm</td>
      <td>Similar useful radiometric spectral range</td>
    </tr>
    <tr>
      <td><strong>Ceiling, Full Well</strong></td>
      <td>~8.5×10<sup>4</sup> e<sup>&minus;</sup> (ceiling)</td>
      <td>~2×10<sup>5</sup>e<sup>&minus;</sup> (well)</td>
      <td>Mitigated by signal averaging, except where single frame range is important</td>
    </tr>
    <tr>
      <td><strong>Cooling</strong></td>
      <td>External TEC only</td>
      <td>Built-in one-stage TE cooling (~5 °C)</td>
      <td>Modest cooling, modest noise improvement.</td>
    </tr>
    <tr>
      <td><strong>Chip Support</strong></td>
      <td>1 or 2 voltages  4-7 V<br>2 gates+clk</td>
      <td>Multi-rail, -10V to 15V<br>7 gates+clk,</td>
      <td>TCD1304 has less complexity but with direct shift gate access </td>
    </tr>
    <tr>
      <td><strong>Sensor Chip Cost and Availability</strong></td>
      <td>~&#36;34-&#36;44 (Distributors, Digikey, Mouser, etc.)</td>
      <td>~&#36;1,500–&#36;3,500+(OEM quote only)</td>
      <td>TCD1304DG is 30 to 100 times less costly and available through regular parts distributors</td>
    </tr>
    <tr>
      <td><strong>Sensor + Readout Cost</strong></td>
      <td>~&#36;230 BOM or &#36;475 assembled</td>
      <td>~&#36;3,500–&#36;18,000+ for sensor + drive/readout/TE electronics</td>
      <td>TCD1304 with full implementation is 7 to 80 times less expensive</td>
    </tr>
  </tbody>
</table>

---

<br>

## <font color="#3b6998"> Open Instruments for Open Science</font>
The contents of this repo are part of our effort in ***Open Instrumentation for Open Science***.  

We believe that access to doing great science should not be limited to those privileged in funding and affiliation nor held ransom to the extractive and exploitative market in scientific instruments.  Moreover, researchers may feel better served by instruments developed by other scientists who actually use them and have decades of experience designing professional instrumentation at national laboratories and as university faculty.

At this writing, we have received requests and helped scientists working in Europe, Africa, India, Canada and the USA.

One very important way that you can help under-resourced scientists is by clicking the "Sponsor" button at the top of this repo.   The funds go to helping to make more instruments more available to more scientists around the world.

## <font color="#5a6b7c"> *Permissions, no warranty or guarantee, etc.*</font>
Permission is hereby granted for you to build and use these boards and codes in your lab and for your personal use.
Please cite appropriately if you use these in your published work.

Portions of the hardware-locked timing architecture and other aspects of the design, are subject to pending patent protection.

Please contact me if you need/want:
<ul>
<li>
Pre-assembled boards
</li>
<li>
Advice in building or bringing up your boards
</li>
<li>
Customization
</li>
<li>
Permission for use in a product or other commercial effort
</li>
</ul>

And of course, no warranty or guarantee is given whatsoever.  We did our best.

Please feel to send questions by email.  And, don't forget to click the "Sponsor" button (or contact me directly).

---

## Repository Contents

This repository contains the complete ecosystem required to build, validate and use the system:

- Hardware: Fab files (gerbers, drill and place files and BOM).
  - SPI sensor board · [Schematic (PDF)](Electrical_Designs/TCD1304_SPI_Rev0.2b/TCD1304_SPI_EasyBUild.pdf) · [PCB layers in ECAD Forge](https://ecadforge.app/?url=https%3A%2F%2Fgithub.com%2Fdrmcnelson%2FTCD1304-Sensor-Device-with-Linear-Response-and-16-Bit-Differential-ADC%2Fblob%2Fmain%2FElectrical_Designs%2FTCD1304_SPI_Rev0.2b%2FTCD1304_SPI_Rev2EB_Fab250619.zip&view=pcb)
  - Analog board · [Schematic (PDF)](Electrical_Designs/TCD1304_Analog/TCD1304_Analog.pdf) · [PCB layers in ECAD Forge](https://ecadforge.app/?url=https%3A%2F%2Fgithub.com%2Fdrmcnelson%2FTCD1304-Sensor-Device-with-Linear-Response-and-16-Bit-Differential-ADC%2Fblob%2Fmain%2FElectrical_Designs%2FTCD1304_Analog%2FTCD1304_Analog_Fab_251125.zip&view=pcb)
  - All-in-One FlexPWM (earlier design) · [Schematic (PDF)](Electrical_Designs/TCD1304_All-In-One_FlexPWM/TCD1304_All-in-One.pdf) · [PCB layers in ECAD Forge](https://ecadforge.app/?url=https%3A%2F%2Fgithub.com%2Fdrmcnelson%2FTCD1304-Sensor-Device-with-Linear-Response-and-16-Bit-Differential-ADC%2Fblob%2Fmain%2FElectrical_Designs%2FTCD1304_All-In-One_FlexPWM%2FTCD1304_All-in-One_FlexPWM_FAB_250808.zip&view=pcb)

- Firmware: An Arduino-compatible "sketch" and a high-performance header-only C++ library.

- Host Software: Python-based CLI and class libraries with real-time graphics and offline data processing.

- Validation:  Performance metrics posted in this README and supporting data.

- Documentation:  Instructions for obtaining and working with the hardware and software, technical notes and tutorials on optical design and electrical design supported by a collection of SPICE models, and a command summary in the appendix.

A careful reading of this README provides background to understand the design and how issues are addressed to achieve linearity and reproducibility with a CCD based detector.

### Comments on hardware files and assembly

#### Hardware files and assembly

This is a two board system, sensor and controller.  This provides better noise performance, and mechanical stability compared to a single board system.

#### Sensor board files

In this repository you will find the FAB files for the sensor board in the subdirectory of this repository [TCD1304_SPI_Rev0.2b](Electrical_Designs/TCD1304_SPI_Rev0.2b) (gerbers, drill files, parts list, etc).  We do sometimes assemble this ourselves.  More often we have it assembled by a PCBA service such as Aivon (formerly ALLPCB) or PCBWAY.

#### Controller files

The files for the controller are [in this repository (click here)](https://github.com/drmcnelson/Instrumentation-Controller-T4.0-Rev3).  Please do download these files and also build the controller, or have the controller built for you or ask me for one.

The controller is a critical part of the design because of its ability to change timing patterns mid-stream.  We use this to implement the idling scheme for the clearance engine and for precise timing and stability of the ADC and its voltage reference system.

#### Cost and assembly

Component costs are currently &#36;110 for the sensor board and &#36;90 for the controller, or &#36;230 for the set, plus the time it takes to do the assembly work.  The passives are generally 0603, some are 0402 and two of the ICs are 0.5mm pitch.  It takes us a few hours per board for hand assembly, or about one day per board set.

We recently switched to using a PCBA service for the SMT parts.  Normally this would bring our costs to &#36;290.
With tariffs our cost per set is now &#36;395 to &#36;475 depending on the clearance agent.  We feel that compared to hand assembly it is still a bargain. 

### Comments on software files and bring up


#### Firmware

The firmware [(here)](Firmware/), written for the T4, includes a header-only library to operate the sensor, and a "sketch" file (Arduino source code, similar to C++) that implements human readable commands and responses, operates the sensor to produce frames by clock or hardware trigger, and sends the data back to a host computer.

We expect that the firmware provides all of the functionality you may want for almost any sort of experiment.  However, we provide the TCD1304 library and the complete source code so that you can modify it if you wish.   We work with the code using the Arduino IDE for compilation and Emacs as an external editor. 

#### Python user interface with graphical display

The Python code directory [(here)](Python/) provides

<div style="margin-left:1em;margin-right:1em">
<ul>
<li> <b>TCD1304Controller.py</b> a run-time controller program that can function as a command line user interface with real time graphical display or as a class library to operate the instrument and save data to ASCII disk files.
</li>
<li> <b>DataReader.py</b> an off-line class library and utility program to work with and graph the saved data in 2-d or 3-d
</li>
<li>
A collection of bash shell scripts that use DataReader.py to generate graphs of various sorts.
</li>
</ul>
</div>

The software design emphasizes flexible simplicity and performance, again with anticipation that scientist users can modify the Python code to their purposes.   The command "help" lists detailed help text from the controller and from the Python code.


### Comments on construction of the spectrometer

Construction of the spectrometer used for testing the new sensor is described below [(here)](#spectrometer-design-and-construction).
We use a 1200/mm grating and 200&mu;m entrance slit with a focal length of 2 1/4".
Total cost of materials for the spectrometer is under &#36;450, including the electronics (this repo), optics and mechanical parts.


### Electronic design

A tutorial on electrical design for CCD sensors and spectroscopy is included [here](#electrical-design).  The section begins with the datasheet and characteristics of the sensor, proceeds to signal conditioning and driving an ADC, and finishes with a section on the gate driver, residual charge transfer and elimination of ghosting. SPICE files are included in a subdirectory of the repo.  You can modify the SPICE files to investigate your own designs.

### Comments on details of charge clearance, CCDs, ADCs and timing

In the closing sections of the technical tutorial, we present two somewhat more nuanced topics and implementation of their solutions in the hardware-locked state engine.  In the section on [residual charge effects](#residual-charge-effects-and-mitigation) we describe the phenomenology of harvesting charge from the photodetector region, develop a predictive model for "ghosting" and demonstrate clearance to below noise.

In the section on [details of CCDs and ADCs](#further-details-of-ccds-and-adcs) we describe an interaction that is important in reducing non linearity to a few tenths of a percent INL. Finally, we describe the implementation of these ideas in our [hardware locked state machine](#orchestration-and-the-idling-engine-state-machine).

### Closing comments on contents and getting boards

The fab files and code provided in this repo, and in the controller repo, plus some cabling and a host computer, should be sufficient to assemble the boards and get your detector system up and running.  Feel free to contact me for consultation or pre-assembled boards (time permitting).  And needless to say, donations are very much appreciated, please find and "click" the sponsorship button above.


***
***

## Getting it all up and running

The complete system comprises a sensor board, controller board, host computer and firmware and software.
- The **sensor board fab files** are in the [TCD1304 hardware sub-directory](Electrical_Designs/TCD1304_SPI_Rev0.2b).
- The **controller fab files** can be downloaded from our [repository for the controller](https://github.com/drmcnelson/instrumentation-controller-t4.0-rev3).
- The **firmware files** are in this repository in [the firmware sub-directory](Firmware).
- The **host client software files** are in this repository in [the Python sub-directory](Python).

The above, plus some cabling and a host computer, should be all you need to build and operate the detector system.  If you get stuck, contact me.

This is what it looks like, sensor board on the left, controller on the right, connected by a ribbon cable and power. (Power is managed by the controller).
  
<div align="center">
<img src="Images/TCD1304_sensor_system_photo_p600.jpg" width="40%">
</div>
<br>

As a preface to the detailed instructions for obtaining and working with the boards and software we first present the following overview of how the hardware and software all go together and work with each other.

### Overview of the hardware-firmware-software architecture

The **sensor board** is operated through four input pins, a clock and two gates plus a fourth for the "convert" pin of the ADC, plus an SPI interface which retrieves the data from the ADC.  These are all carried over the ribbon cable.

The **controller** connects to the host over USB and appears to the host as a **serial port device**.  The commands and responses are all ASCII, data is asynchronous binary or ASCII.

The controller also has a trigger input, a sync output, additional digital i/o pins, a precision voltage reference output (2.048V) and analog inputs.  We often use the trigger, sync or dio pins to synchronize with other equipment and the voltage reference with an analog input to read a thermistor.

<p align="center">
<img src="Images/High-Level-Architecture.jpg" width="60%">
</p>

The controller has a **FlexPWM** module which is programmed to serve as timing generator for the clock, gates and ADC convert signals, and an **SPI module** to read the ADC. A small set of interrupt service routines maintain frame counters, measure exposure times, and so forth.

Completed frames comprising the data and various parameters are organized under a C struct and put onto a **ring buffer**.  In the main thread, the function loop() checks the ring buffer, sends pending data frames to the host, and processes command inputs from the host computer.  Every command is acknowledged by sending "DONE" back to the host.

<p align="center">
<img src="Images/High-Level-code-diagram.jpg" width="60%">
</p>

The Python code, running in the host, represents the sensor device and its controller through a class object, TCD1304CONTROLLER.  A multiprocessing thread TCD1304port listens to the port to receive data frames and messages sent in response to commands, and interacts with the main thread through a set of queues; the data queue, a queue for commands to send to the controller and a graphics queue for real time display.  The graphics window runs in a separate thread also.

Thus we have two levels of buffering, one in the controller and one in the host software, and commands and data are serialized on both ends of the interconnection between the host and controller.

The sensor board internals include the TCD1304DG sensor, gate drivers, analog signal conditioning and ADC.  The external interface comprises the three gate inputs, and the conversion command input to the ADC and the SPI interface to retrieve the data.

<p align="center">
<img src="Images/High-Level-SensorBoard.jpg" width="25%">
</p>
<br>

Achieving linearity and reproducibility is a collaboration of hardware and firmware. The analog subsystem and ADC provide linear response to spectroscopic signals, the gate drivers enable effective retrieval of charge and the firmware provides effective timing to manage the state of each component, control exposures and retrieve data.


### Assembling or Obtaining boards
You can assemble the boards yourself, or if you prefer, please feel free to contact me to coordinate with a PCBA service or send you pre-assembled boards (depending on supply).

If you want to assemble your boards, and this is your first time assembling an SMT board, search for an introduction to DIY SMT assembly, [for example here](https://www.kingfieldpcb.com/essential-tips-for-diy-smt-assembly/).

Here are some notes on how we do assembly.
We order PCBs from Aivon (formerly AllPCB), JLCPCB, or PCBWay. We usually order parts from Digikey, but we also use Mouser and Newark.  We use Chip Quik no-clean solder paste in a syringe dispenser with fine needle tips that we order separately. And we use a reflow oven that we purchased through ebay for about &#36;200, and sometimes we use a temperature controlled rework heating stage that we purchased through Amazon.

### USB connection
We recommend using a powered USB hub with switches to turn individual USB devices off and on. When you shop for this, make sure it supports high-speed (at least USB2.0) and can supply at least 1A per port.  For example, a powered 7-port USB hub should be able to supply at least 1 A &times; 5 V &times; 7 ports = 35W.  

### Loading the firmware
After the boards are assembled, you will need to install the Teensy board in the controller, and compile and load the code into the Teensy. (If I send you boards, this will already be done). You will most likely want to use the Arduino IDE to program the controller. See here for [instructions to setup the Arduino IDE for Teensy.](https://www.pjrc.com/teensy/td_download.html)   The Teensy needs to be connected by USB to your host computer for this step.

The firmware codes are found in the repo in [the Firmware subdirectory](Firmware).

	(In the following, the "261210" in the directory and file name, is the date of this version of the firmware.  If there is a newer version when you read this, use that one.)

    TCD1304Device_Controller_261210/
    
      TCD1304Device_Controller_261210.ino  - The controller program with CLI
    
      TCD1304Device2c.h  -  A header-only C++ library for the TCD1304 and Teensy4.x (iMXRT106x)
      
      parselib2.cpp      - A string parsing library for the CLI
      parselib2.h

      Doxyfile          - Doxygen configuration file
      

The Arduino IDE requires that the "ino" file and directory have the same name.

#### Hardware gain setting

As of this update, the default amplifier gain setting for the sensor board is gain = 1 on each side of the differential amplifier (differential gain = x2).  As shown in the graphical metrics data, the output swing of the TCD1304 is to 1.8V.  And, rather than saturation, that voltage seems to be a circuit limit in the output the sensor chip.  (The original release of the hardware was configured per the TCD1304 datasheet which says the chip saturates at 600mV, this is  corrected in this release.)

Gain is configured in the second stage amplifier IC5, the THS4521. This is a fully differential amplifier, or FDA. The gains are equal to R12/R10 and R13/R9.  
  
  The default configuration provides a full scale range of about 4.096V.  This  corresponds to a gain of 1 on each side of the FDA.  We use 1.00K, 0.1%, 1/10W resistors for all four of R9, R10, R12 and R13.
  
  If you decide to customize the gain setting, make sure that you use 0.1% tolerance resistors or better and be sure to match the gains on each side of the FDA.  Remember that the output of the TCD1304 is from 2.5V and swings downwards.  Set RV1 to the midpoint of your swing.  If you are using high gain and clipping, be careful that your dark level is at least 50-100mV above zero so that you can accurately measure the noise and variance.
  
  Finally, save the gain setting in the controller's EEPROM, like this
  
  		TCD1304Controller>  store gain 1


#### Support of earlier releases

With this release, the All-In-One will return to its own repository.  We will be updating that soon.  We do retain a directory for the FAB files and the TCD1304 library still supports the AIO through a macro.  However, at the current performance metrics for the 16 bit sensor system, an MCU analog input is simply not a satisfactory alternative.  That said, the macro for the AIO is still present in TCD1304Device2c.h,

      //#define ALLINONEBOARD

#### Customizing your code

If you want to customize the firmware, it is recommended that you create a new directory, copy the files to that directory and rename the ino file per the above.

After installing the Arduino IDE and Teensy package, you should be able to double click on your new .ino file to start an IDE session, or start the IDE and navigate to the directory and open the file.  

### Setting up and running the Python codes

Python codes and Bash scripts for operating the TCD1304DG sensor and working with the data, all under Linux, are provided in the repo under the [Python subdirectory](Python).

The codes have been used with the Fedora Cinnamon Spin, which you can [download from here](https://fedoraproject.org/spins/cinnamon).   This uses xorg rather than Wayland, the desktop is Win7-like and it is easy to work with terminal windows. We have also done some preliminary testing in Ubuntu.

#### Installing the Python environment

The command to install the Python environment and libraries used by the codes is as follows (in Fedora, use apt-get or aptitude in Ubuntu):

```bash
    $ sudo dnf install python python-numpy python-scipy python-matplotlib python-pyserial
```

#### Setting up the Python TCD1304 software

To setup the Python codes from this repo, unpack or download the files from the repo's Python subdirectory to a directory on your Linux machine; somewhere under your personal user directory works just fine.  And, set the permissions to allow execute  (chmod a+x *.py, and chmod a+x *.sh).

Here is a list of the files provided in the Python directory

    TCD1304Controller.py   - User interface and Class library
    
    GraphicsWindow.py      - Libraries used by TCD1304Controller.py
    GUIWindow.py
    TextWindow.py

    DataReader.py          - Offline library and graphics utility

    SetupPATH.sh           - Adds the code directory to PATH
        
    Graph*.sh              - Analyses and graphics using DataReader.py
    
    

<br>

#### Running the client software

You will want to add the directory for the Python and bash scripts to your PATH. You can do this by adding the following line to your .bashrc.  The same command can be run from a terminal session for that one session.  Note the leading ". "

```bash
    $ . pythoncodesdirectory/SetupPATH.sh
```

Make sure that your sensor controller is connected to your computer with a USB cable, that the cables are connected correctly if you are using the two board implementation, and then turn on the power and wait about 1/2 minute.

Now you can run the controller program.

```bash
    $ TCD1304Controller.py
```

The controller should open a graphics window.  The desktop will look something like this. (This spectrum is with an early exploratory platform. See the images at the top for actual spectra from the present hardware.)

<p align="center">
<img src="Images/Screenshot_from_2026-01-04_17-29-11.jpg" width="60%">
</p>

Notice that in the console window, we have a prompt.  This is the command line interface presented by the Python program.  The Python CLI provides high level commands such as wait, loop, save to disk, batch and shell commands, etc., and passes all other commands to the hardware.  The command **help**, produces a listing of the commands recognized by the hardware and Python CLIs.   A listing of the software and firmware commands can be found at the [bottom of this readme](#appendix-a---quick-command-list).

#### Firmware command line interpretor
**The firmware** provides commands at three levels.  The high level commands include the following to collect clocked or triggered data.

       tcd1304cli> read <n frames> <exposure> <frame interval>
       tcd1304cli> trigger <n frames> <exposure> <frame interval>

These commands collect a set of frames with the specified exposure and frame interval, controlled in entirety from the FlexPWM.  The shortest exposure is around 10usec, depending on the master clock setting.  The frame interval has to allow time for readout and transfer to the host. Readout runs after exposure. After readout completes, the FlexPWM runs an idle state that keeps the detector free of residual charge and stabilizes the ADC and voltage reference (against transients at the start of the next read).  The times are entered in seconds.  The metrics listed at the top of the document were obtained in this mode.

We retain an early form of the read command for back-to-back exposures.  These are run from the PIT (program interval timer) and an ISR.  The readout is launched by the ISR and runs during the next exposure. The shortest exposure for back to back exposures is therefore about 8msecs.  The readout uses the FlexPWM, but the exposure timing is entirely in the PIT.

       tcd1304cli> read <n frames> <exposure>       
       tcd1304cli> trigger <n frames> <exposure>

The trigger input can be configured as follows, where \<option\> can be any of rising, falling or change, pullup or nopullup, or pin \<pin-number\>.

       tcd1304> configure trigger <option>

**Middle level commands** including **setup pulse loop...**, **setup pulse..**, **setup timer**, **start** and **trigger**, provide data collection capabilities with detailed control of the timing for the pulse sequence that operates the sensor.

**Low level commands** provide register level access to the FlexPWM timing generator in the MCU.

**The Python controller program** saves incoming data onto a queue. The command **save \<filespec\>** retrieves and writes the data to disk.  The command **clear** empties the data queue without writing to disk.  The saved data includes the "0" frame. The first exposure interval is frame 1.

Data frames can be added using **add all** which sums all of the data into one frame, or **add all after n** which sums all the frames after the first "n" frames, or **add ensemble(s)** which sums the data at each index in the frame set.  After adding the frames, you can use **save** as above, or collect more data and add again.  (See the next section "On Linearity and Reproducibility...")

Following is an example that shows the data produced with a single frame at low intensity compared to that produced by adding 100 frames collected at the same signal intensity.  The signal to noise ratio increases by a factor of 10 as expected (&radic;<em>N</em>).  Aside, being able to add data frames and obtain meaningful data is possible only when your instrument is linear.  We will discuss this in further detail in the next section.

<p align="center">
<img src="Images/fluorescent_signalaveraging_N1_N100_annotated.jpg" width="60%">
</p>

The program and class library **DataReader.py** can be used to work with the offline data.  The command line accepts python language statements and can produce graphs.  Setting variables x, y, y2, yscatter, etc., generates a 2-d graph.  Setting surface or image generates a 3d surface or heatmap.

The following example generates a simple 2-d graph of electron counts divided by exposure time. Omitting --output sends the graph to the screen.  More examples are included in the bash scripts in the distribution.
       
       bash# DataReader.py mydatafile \
               d=dataset[0] \
               x=d.xdata \
               y="d.frames[-1].dataCounts()/d.exposure" \
               xlabel="\"Wavelength(nm)\"" \
               ylabel="\"Counts/sec\"" \
               --output mydatafile.png

To list all of the available variable names and data associated with a file,

       bash# DataReader.py mydatafile --dump

The data files are in ASCII and human readable.  If you wish, you can  work with the files using a spreadsheet program.  The advantage of DataReader.py, whether you use it from the command line or as a library, is that it parses the file into Class objects and you can use the full power of the Python libraries to work with the data.


---

## Spectrometer Design and Construction
The following describes a simple approach to designing a spectrometer, and in particular the instrument that we used to test the new sensor device.  We offer a formalism in which the choice of lenses and grating emerge in a simple way from the choice of spectral range and the size and pixel density of the sensor.

For our design, we use a transmission grating rather than a reflecting grating and folded geometry. The transmission geometry is simpler and provides good performance with reasonable cost. The following pictures show (a) the inside of the instrument, sometimes referred to as the "optical bench" and (b) the cover which is constructed of black opaque plastic.  The base is aluminum plate.  The sensor can be seen mounted after the second lens and the controller can be seen at the top rear of the cover with a blue USB cable running to the computer.  For the present design we chose a center wavelength at 500nm.  The wavelength range is 450nm. Optical resolution is about 0.5nm with a 50um slit.

<p align="center">
<img src="Images/SpectrometerAssembly_cropped.jpg" alt="Spectrometer Assembly" width="33%" height="auto">  
&nbsp;
<img src="Images/SpectrometerHousing_cropped.jpg" alt="Spectrometer Assembly" width="50%" height="auto">  
</p>

The parts list for the above is:

<ol>
<li>Grating, 1200 grooves/mm, Thorlabs GT50-12, &#36;250</li>
<li>200&mu;m entrance slit, DIY-Optics.com, ~&#36;30</li>
<li>Plano Convex lenses (50mm to 70mm bfl), ebay, ~&#36;20</li>
<li>SMA905 fitting, Amazon, Digikey, Mouser, Ebay ~&#36;15</li>
<li>Aluminum plate, OnlineMetals.com or Amazon</li>
<li>Mounts produced with a 3-d printer</li>
<li>Opaque black plastic sheets and black PVC tape, Amazon</li>
<li>TCD1304 sensor board and controller from this repo, with cables</li>
</ol>

### Design of a CCD Spectrometer
The following diagram shows the transmission geometry.  Two lenses sandwich a grating with an aperture at the focal point of the input and the sensor at the focal point of the output and oriented parallel to the grating. 

<p align="center">
<img src="Images/SpectrometerTransmissionGeometry.jpg" width="60%">
</p>

A productive way to think of this is that the optical system images the aperture onto the sensor, the grating transforms wavelength to angle, and the sensor samples the resulting spatial pattern.

#### The "master equation" and an essential criterion
If there can be said to be a "master equation" for a CCD spectrometer, it would likely be the following 

<p align="center">
δλ/Δλ = M w<sub>slit</sub>/L<sub>D</sub> 
</p>

wherein the ratio of spectral resolution δλ to range Δλ, is equal to that of the widths of the slit w<sub>slit</sub> and detector L<sub>D</sub> multiplied by the optical magnification M.

The optical magnification contains a factor for the geometry multiplying the ratio of the two focal lengths,

<p align="center">
M = (cos(θ<sub>in</sub>)/cos(θ<sub>out</sub>)) &times; (L<sub>F</sub>/L<sub>C</sub>)
</p>

For a CCD detector, we have a fixed number of pixels N<sub>pixels</sub> with which to sample our spectra.  Quite obviously it serves little use to have a peak of width δλ occupying less than a few pixels.  In practice a good choice is 5 pixels.  Therefore we want that

<p align="center">
δλ/Δλ > 5/N<sub>pixels</sub>
</p>

For the TCD1304 we have 3648 active pixels in approximately 30mm of length. Therefore we want Δλ/δλ &lt; 729.

<p style="margin-left:2em;margin-right:2em">

Example:<br>

For 0.5nm resolution, our spectral range can be as large as 364.8nm.  To accomplish that with a 50um slit we need a  magnification of 0.82.

</p>

#### Center wavelength and geometry
We noted in the above that the magnification term is simply the normal magnification (ratio of focal lengths) multiplied by a term for the  geometry as the ratio of the two angles.

The geometry follows from our choice of the center wavelength, and our choice of grating, through the following equation, 

<p align="center">
G λ<sub>0</sub> = sin θ<sub>in</sub> + sin θ<sub>out</sub>. 
</p>

where G is the line density for our grating.

<p style="margin-left:2em;margin-right:2em">
Example:<br>
  
For G = 1200 l/mm and a center wavelength of 500nm, we find that the sum of the sines is 0.6.   If we set the exit angle to 0, then we have θ<sub>in</sub> = 37 degrees. (A 1200 lines/mm, 500&nbsp;nm glass transmission grating will usually be blazed at 37 degrees.  See Thorlabs or eBay.)
</p>

#### Focal lengths, range and resolution

The spectral range to be covered by the instrument is a function of  the geometry, the size of the detector and the focal length of the output (focusing) lens,

<p align="center">
G Δλ = cos(θ<sub>out</sub>) L<sub>D</sub>/L<sub>F</sub>
</p>

<p style="margin-left:2em;margin-right:2em">
Example:<br>
  
We want a range of 364.8nm.  Therefore the right focusing lens will have a focal length L<sub>F</sub> = 1 &times; 30 mm/(1200 l/mm &times; 364.8nm) ≈ 68mm.
</p>

The spectral resolution is a function of the geometry, the size of aperture, and the focal length of the input (collimating) lens,

<p align="center">
G δλ = cos(θ<sub>in</sub>) w<sub>slit</sub> / L<sub>C</sub>
</p>

<p style="margin-left:2em;margin-right:2em">
Example:<br>
  
We want a spectral resolution of 0.5nm with a 50um slit.  Therefore the right collimating lens will have a focal length L<sub>C</sub> = 50um &times; 0.8/(1200 l/mm &times; 0.5nm) ≈ 66mm.
</p>

Notice that our angles and focal lengths agree with our expected magnification factor, (0.8/1) &times; (68/66) = 0.82

#### Diffraction limit

One more thing to check is that we are not asking for resolution that is better than our **diffraction limit**. For the focus the diffraction limit is
<p align="center">
 δλ<sub>diff</sub> = 1.03 λ<sub>0</sub> M Δλ / 2 L<sub>D</sub> tan(NA)
</p>
and for the grating we have
<p align="center">
 δλ<sub>diff</sub> = 0.84 λ<sub>0</sub> cos(θ<sub>in</sub>) / 2 G L<sub>C</sub> tan(NA)
</p>

where NA = n θ is the numerical aperture, n is the index of refraction and θ ≈ λ<sub>0</sub>/w<sub>slit</sub> is the angular spread at the entrance and focus spot. Both of the diffraction limit formulae reduce to approximately δλ/2.  In other words, for this instrument δλ<sub>diff</sub> ≤ δλ/2.
<br>

That completes the design, for our purposes.  

#### Construction

After settling on the parameters and digging through our box of lenses and gratings and aluminum plate, and perhaps ordering a few things from ebay or Thorlabs, it is time to build the spectrometer.  We start with our Al plate and draw two lines intersecting at the selected angle for the incoming and outgoing optical axes.  The vertex is where the grating will be mounted.  Then holes are drilled to mount the lenses, each at about 20 to 30 mm from that vertex to leave space for the grating housing.  We 3-d printed the mounts for the grating and lenses.  Then, mounting one lens at a time, we use a flash light to find the location of the focus of each lens along its line. That is where the aperture and sensor will be located. Note that the sensor is actually 0.7mm behind the face of its window.  We drill the remaining mounting holes, install everything, apply black tape to dampen stray reflections, and connect the cables to the sensor. We tweak the location of the sensor while monitoring the spectrum with the software with a fluorescent lamp as input.  Now we cover the instrument with a non reflective case, save a fluorescent spectrum and calculate the coefficients to convert pixel number to wavelength and load them into the instrument (see the firmware command "coefficients").


<br>

***

### Introduction to CCD Readout

The basic function of a CCD sensor is that it records a discrete pattern of light in space (or wavelength) onto an array of photodetectors, which are then read back as a discrete series of voltages. Since this readout involves clocking the CCD shift register, the output becomes a series of voltages in time.

The following is a simplified circuit model for a linear CCD.  We show an array of pixels each comprising a photodiode and capacitor connected by a switch to one element of an analog shift register. In this example each element of the shift register has two gates which are used to shuttle charge packets along the register.

<div align="center">
<img src="Images/Device_simplified_single_channel.jpg" alt="CCD Readout" width="55%">
<p align="center" style="margin-left:5em;margin-right:5em">
(From an archived application note, Toshiba)
</p>
</div>

The following shows a simplified structure for a single pixel, pink indicates N doping. It is somewhat reminiscent of an FET.  Charge accumulates in the photodiode.  Applying a positive voltage to the shift gate (SH) opens a channel and biases the shift register to "shift" charge from the photodiode into the adjacent bucket in the analog shift (readout) register.  The electrode labeled φ corresponds to one of the gates that move charge along the readout register.

<p align="center">
<img src="Images/DeviceInternals_pixel.jpg" alt="CCD Readout" width="25%">
</p>

After pulsing the shift gates (all together) and moving charge from each of the photodiodes into its bucket in the shift register, we apply a pattern of pulses to the shift register to shuttle the charges from bucket to bucket and then into the output circuit.

<p align="center">
<img src="Images/ccdclockedreadout.jpg" alt="CCD Readout" width="70%">
</p>

What make this situation different from other electrical design tasks, is the possibility of a valid signal spanning as little as one pixel.  To digitize the full range of signals that can be produced, the circuit and ADC together, have to settle to within 1 LSB within the time afforded by the sampling window of the ADC.  The sampling window is usually about 1/2 of the period of the sampling clock.  So, our circuit must be able to respond and settle on a time scale that is 2 &times; <em>n</em>-bits &times; ln(2) times faster than the sampling clock.  For a 16 bit digitizer running at 1MSPS, we need to slew full scale and settle in 50 nsec.

But this is only part of the challenge.  In addition to the signal characteristics, we also have to be concerned with adequately driving the gates while avoiding effects such as push-through; that is where the strong pulses needed to drive the gates in the sensor generate transients on the power bus and ground which then disturb the ADC.

A third challenge is that sampling and readout in a CCD instrument are not continuous; we have quiet periods while the photodiodes integrate light followed by active periods where we acquire the readout from the array.  Modern ADC's go into a standby mode when not active and may ring on the first samples after being awoken.

Altogether there are several challenges that originate in the task of reading a CCD detector.  With that overview, let's talk about circuit design for a CCD.

---

## Electrical design

We now describe some of the elements of circuit design for a CCD based spectrometer (or imaging system).
This will be something of a tutorial.  The idea is to support open science.  That includes being open about what you need to know to design something like this for yourself. We assume some basic knowledge of electronics.  The "attentive reader" will note that we make extensive use of SPICE models.  A set of these is provided in the [SPICE subdirectory](SPICE/).  These form the basis of many of the illustrations shown in this README.

We start with characteristics of the TCD1304DG and then proceed through signal conditioning, interfacing to the ADC, the gate drivers, and the power architecture.  Our description of the sensor is initially at a level sufficient to develop the basic electrical design.  Later we will revisit these devices in more detail, drawing from a classic paper in the literature of the CCD detector, and develop the final touch that gets us to metrologic performance with &lt; 0.2% INL.  First, we need some of the basics for reading and operating a CCD and interfacing to an ADC.

### TCD1304DG electrical characteristics and operation
The TCD1304DG datasheet can be downloaded [here](https://toshiba.semicon-storage.com/us/semiconductor/product/linear-image-sensors/detail.TCD1304DG.html).
The device architecture is shown in the following figure found on page 2 and labeled "Circuit Diagram".  We see a photodiode array, shift gate (SH), integration clear gate (ICG), CCD analog shift register and signal output buffer (OS), with pins SH, ICG, master clock ΦM, and OS plus power and ground.

<div align="center">
<img src="Images/TCD1304_internaldiagram.jpg" alt="TCD1304 internal diagram" width="60%">
<p align="center" style="margin-left:5em;margin-right:5em">
TCD1304DG "circuit diagram", from page 2 of the datasheet.
</p>
</div>

#### Timing diagrams
Operation of the device is shown in the following timing diagrams which can be found on pages 6 and 7,
<div align="center">
<img src="Images/TCD1304DG_TimingDiagrams.jpg" alt="TCD1304 internal diagram" width="90%">
<p align="center" style="margin-left:5em;margin-right:5em">
TCD1304DG timing diagrams, (a) coherent shutter and exposure, (b) "electronic shutter function", from page 6 and 7 of the datasheet.
</p>
</div>

As depicted, exposure begins and ends on the trailing end of pulses asserted on the SH pin, readout begins following assertion of SH and ICG together, and thereafter, data is clocked out at 1 pixel per four cycles of the master clock ΦM.

#### Gate capacitances

A table of capacitances for these pins is found on page 5. Without going into the details of how CCDs are constructed ([see here](https://www.chronix.co.jp/chronixjp/material/pdf/chronix/CCD-Image-Sensor-English.pdf)), we can infer that the large capacitance of the SH and ICG pins are consistent with these playing an important role in harvesting charge in the device. Four clock cycles per pixel readout further indicates a 4 cycle type CCD analog shift register. 

We discuss how to drive the gates, and in particular the shift gate [here](#gate-driver-and-analog-signal-integrity).  The present discussion focuses on the analog signal conditioning part of the design.

<div align="center">
<img src="Images/TCD1304_gatecapacitance.jpg" alt="TCD1304 internal diagram" width="80%">
<p align="center" style="margin-left:5em;margin-right:5em">
TCD1304DG "gate capacitance", from page 5 of the datasheet.
</p>
</div>

#### Output characteristics per the datasheet

Electrical characteristics of the TCD1304 output are described on page 3 of the datasheet (excerpted here). We include the diagram from "Note 8" to indicate the origin and direction of the signal in volts.  The datasheet describes the output as a negative going signal from fixed DC level V<sub>OS</sub> to V<sub>OS</sub>-V<sub>SAT</sub>, and gives values 2.5 volts and 600mV for V<sub>OS</sub> and V<sub>SAT</sub>.  The variances are listed as quite large, 1.5V to 3.5V and min  0.450V respectively.  The output impedance is listed as 500Ω (max 1kΩ).
<p align="center">
<img src="Images/TCD1304_electricalcharacteristics.jpg" alt="TCD1304 output characteristics" width="80%">
<br>
<img src="Images/TCD1304_outputdiagram.jpg" alt="TCD1304 internal digram" width="40%">
</p>

In fact, V<sub>SAT</sub> actually runs to 1.8V and the limit is not saturation in the sense of saturating a detector well.  The swing 2.5V - 1.8V = 0.7V which is one diode drop above ground.  The output stage of the sensor, a floating node (a diode acting as a capacitor) and NMOS follower, simply run out of room at this point. We will show the data in a moment.

#### TCD1304DG noise (actual)
The TCD1304DG datasheet reports dark noise as 2mV (typ, max 5mv) with 10 ms exposure. The following shows our measurement of the dark noise as a function of exposure time using our 16 bit sensor board.  As expected, dark noise is linear in exposure time. But there appears to be a floor for dark noise at about 0.6mV, which it approaches for exposure times less than 20ms. 

<div align="center">
<img src="Images/TCD1304_noise.jpg" alt="TCD1304 noise" width="50%">
<p align="center" style="margin-left:5em;margin-right:5em">
Dark noise vs exposure time in the new sensor device.
(Electrical noise with sensor removed is ~14uV)
</p>
</div>

Removing the chip from the board, the electrical noise is about 14uV. So it seems that the dark noise signal at 0.6mV really does originate in the sensor chip.

Dark noise is known to be related to temperature with the usual Boltzmann dependence.  Generally only modest changes in noise are achieved with modest cooling.

#### TCD1304DG output (actual)

The following shows the actual output swing of the TCD1304DG.  These are mean intensities (blue) and variances (orange) for 800 frames collected at each exposure time.  The means and variances are calculated pixel by pixel at each exposure.  The graphed quantities are the medians of the mean and variance over the array.

Notice that the output swing goes to 1.8V and it closely follows the linear fit line to 1.25V.  The datasheet specifies 600mV as saturation, and is obviously not correct.  Moreover, this 1.8V output corresponds to one diode drop above ground, most likely a limit of the output circuit rather than saturation.  Further, at full scale we do not see blooming in the spectra shown at the top of the README,

Also notice that the variance collapses almost as soon as the mean leaves the linear fit line.  Variance measurement requires a large headroom equal to several times noise.  In this circuit we have a full scale range of 4V.  We are likely seeing collapse as the output begins to approach its limit at one diode drop above ground inside the TCD1304.

<div align="center">
<img src="Images/PTC_Gain2_16.73C_0.052sec_CLK4e-07sec_N810.means.jpg" width="60%">
</div>

<br>

#### Effects of headroom on performance

Traditionally we think of signal to ADC matching, is maximizing the number of bits we use in the ADC.   But that is not exactly the whole story.  We also have to think about headroom.  Even rail-to-rail amplifiers have some performance limits as signals approach the rails.

In the following we compare behaviors with VFS at 4V and 2V.  The smaller range 2VFS just begins to impinge on performance, so the effect is small.  The next increment of course would be clipping.

The following show variance versus mean at two gain settings, VFS 4V and 2V.  Notice the compression in variance when the range is reduced from 4VFS to 2VFS, even while the means seem well removed from the ceiling.

<div align="center">
<img src="Images/PTC_Gain2_16.73C_0.052sec_CLK4e-07sec_N810.globalptc.jpg" width="40%">
<img src="Images/PTC_Gain4_0.050sec_CLK4e-07sec_N810.globalptc.jpg" width="40%">
<p align="center" style="margin-left:5em;margin-right:5em">
Variance versus mean with the AFE configured for 4 V VFS (left) and 2 V VFS (right). Notice the variance compression in the 2 V VFS data, even well below the 1.8 V sensor ceiling.
</p>
</div>

The following show global INL at two gain settings, VFS 4V and 2V.  Notice that with the lower gain setting and more headroom, the linear region continues past 1.1V sensor output while at the higher gain, lower VFS, the curve leaves the linear region at 0.9-1.0V sensor output.

<div align="center">
<img src="Images/PTC_Gain2_16.73C_0.052sec_CLK4e-07sec_N810.GLBINLall_SensorFS.jpg" width="40%">
<img src="Images/PTC_Gain4_0.050sec_CLK4e-07sec_N810.GLBINLall_SensorFS.jpg" width="40%">
<p align="center" style="margin-left:5em;margin-right:5em">
Global INL versus mean sensor output voltage with the AFE configured for 4 V VFS (left) and 2 V VFS (right). Larger headroom preserves linearity past 1.1 V, whereas 2 V VFS begins rolling off around 0.9–1.0 V.
</p>
</div>

### Signal conditioning
The first step in our signal chain is to map the negative output of the sensor onto a positive going range.  This is a flip and shift, for example as follows.

As we saw in the preceding section we have to be cognizant of gain and headroom when we configure our signal conditioning circuits.

<p align="center">
<img src="Images/ccd_output_convert.jpg" alt="TCD1304 internal diagram" width="70%">
</p>

#### Single ended signal conditioning
The following shows a reasonable approach for a simple shift, flip and amplify while accommodating the wide variation in output impedance of the sensor.  We use a dual OPAMP, the ADA4807-2, slew 225V/&mu;s, input noise 3.1nV/&radic;Hz, 0.1pA/&radic;Hz, and input capacitance 1pf. The first unit is configured as a voltage follower to take care of the large variation in source impedance and the second is setup as an inverting amplifier with offset.  This gives us reproducible gain and it provides linear response with reasonably good noise performance, more than sufficient for 12 bit systems such as our "all-in-one".

<p align="center">
<img src="Images/CCD_input_sketch.jpg" alt="CCD signal conditioning" width="80%">
</p>

#### Low noise differential signal conditioning
We use the following approach for 16 bit precision.  Similar to the above, the first unit is configured as a follower but the second is configured as an inverter with offset and unity gain.  The two outputs together provide a differential signal.  In implementation we follow this with a fully differential amplifier (FDA) and a differential input ADC.  For gain we get a factor of 2 for free and make up the rest in the FDA.  Cancellation between the differential pair improves noise performance for our mixed signal environment.

<p align="center">
<img src="Images/CCD_differential_sketch.jpg" alt="CCD signal conditioning" width="70%">
</p>

#### A don't-do DIY circuit
The following shows a design that appears from time to time in DIY postings.  The "inventor" typically omits the voltage-follower and instead goes straight to the inverting amplifier.  This of course makes the sensor part of the gain equation, G = R<sub>2</sub>/(R<sub>1</sub>+R<sub>sensor</sub>).  But the sensor impedance as we noted above, varies from 500Ω to 1kΩ.  If the inventor is aware of the issue, they might (naively) decide to make R<sub>1</sub> very large to drown out the contribution from the sensor.  But if they want gain, then R<sub>2</sub> has to be even larger. Now come the problems. 

<p align="center">
<img src="Images/CCD_singleopamp_problems.jpg" alt="CCD signal conditioning" width="50%">
</p>

With large values for R<sub>1</sub> and R<sub>2</sub> there is a large parallel resistance that dominates the noise density at the input, v<sub>n</sub> ≈ 0.13 &radic;R<sub>//</sub> [units nV/&radic;Hz] (see "Johnson noise").  This creates a trade-off between bandwidth and precision.
And with a very large resistance at the input, the pole formed with the input capacitance of the OPAMP at f<sub>p</sub> = 1/(2πR<sub>2</sub>C<sub>inp</sub>) moves to lower frequency and can be within the bandwidth needed for readout.  The amplifier may be unstable and the data unreliable.  All of this is for a net savings of about &#36;3 for leaving out the voltage-follower.  If you need to report spectra with reproducible intensities, it might be best to avoid devices that take this approach.

#### Another don't-do circuit
This is another circuit that shows up in the DIY ecosystem.  It is a basic transistor circuit that can be found in the first chapters of many electronics textbooks.  Intermediate level texts may treat the non-linearities and other limitations of the circuit including those related to trying to use it to drive an analog input.   Here we will try to explain in a simple way why this is not a good idea for a spectrometer.

The following shows the bare emitter follower in two flavors, on the left with a PNP transistor and on the right with an NPN.  Notice the output is taken at the emitter.
<div align="center">
<img src="Images/BJT_followers_white.jpg" alt="CCD signal conditioning" width="40%">
<p align="center" style="margin-left:5em;margin-right:5em">
PNP and NPN followers.
</p>
</div>
Provided conditions are such that the base-emitter diode is "on", the output can be thought of as being maintained at one diode drop above (below) the input,
<p align="center">
<em>V</em><sub>out</sub> = <em>V</em><sub>in</sub> &plusmn; <em>V</em><sub>BE</sub>
</p>
where V<sub>BE</sub> is the base-emitter voltage.  The basic non-linearity is that V<sub>BE</sub> is not a constant, but is instead a function of emitter current and temperature
<p align="center">
V<sub>BE</sub> = V<sub>T</sub>ln(I<sub>E</sub>/I<sub>S</sub>)
</p>
and the emitter current I<sub>E</sub> varies with the output voltage,
<p align="center">
<em>I<sub>E</sub></em> = (<em>V<sub>EE</sub></em> &minus; <em>V</em><sub>out</sub>)/<em>R<sub>E</sub></em>
</p>
The quantities V<sub>T</sub> for the thermal voltage (~25 meV @RT) and I<sub>S</sub> for the saturation current (10<sup>-15</sup>-10<sup>-12</sup>A), are both temperature dependent.  All of this comes to about 1&ndash;2% variation in gain, if not for the next issue.<br>

The more serious issue, and classic for the emitter follower, arises in the proviso that the  base-emitter is "on".  Consider the following in which we model the emitter follower with 1k resistors for the emitter resistor and load.  Note that without the transistor, the voltage at the node connecting R1 and R2 would be 1/2 of the supply voltage.  We can operate the emitter follower to this voltage and no further. Below this voltage current flows into the emitter.  When the output reaches this voltage the emitter current is zero. Increasing the input voltage only further reverse biases the diode.
<div align="center">
<img src="Images/PNP-EF-R-model6V.jpg" alt="NPN follower Rload" width="50%">
<p align="center" style="margin-left:5em;margin-right:5em">
PNP follower with resistive load.
</p>
</div>

The situation is a little more complicated with a reactive component, c.f. a capacitor, in the load and more so with the switched capacitor input of an ADC. Typical behaviors are summarized in the following.

<div align="center">
<img src="Images/BJT_followers_Cload_Switched_Curves_white.jpg" alt="PNP and NPN with switched capacitor" width="50%">
<p align="center" style="margin-left:5em;margin-right:5em">
PNP and NPN followers driving the ADC sampling capacitor.
</p>
</div>

The PNP(NPN) works very well as a current sink(source), i.e. for the falling(rising) side of the waveform.  On the other side, the maximum slew rate is current limited.  Provided the current required ΔV/R<sub>L</sub> is less than the quiescent emitter current, the maximum slew rate in this part of the response is

<p align="center">
(dV/dt)<sub>max</sub> = I<sub>E</sub>/C<sub>L</sub> = (<em>V<sub>EE</sub></em> &minus; <em>V</em><sub>out</sub>)/<em>R<sub>E</sub>C<sub>L</sub></em>
</p>

For larger ΔV/R<sub>L</sub>, the slew rate drops further to

<p align="center">
(dV/dt)<sub>max</sub> = (<em>V<sub>EE</sub></em> &minus; <em>V</em><sub>out</sub>)/(<em>R<sub>E</sub></em>+<em>R<sub>L</sub></em>)<em>C<sub>L</sub></em>
</p>

Recall that accuracy in an ADC depends on the sampling capacitor being able to reach the input voltage before the end of the sampling window in time.  It is therefore easy to see that current limited slew is something that needs to be considered carefully.  Let's consider some examples.

For 16 bits of accuracy and a 0.5usec sampling window, we need a maximum slew of at least 16 &times; ln(2) &times; 0.6V/0.5usec =  14V/usec (or 10V/usec for 12 bits).  In practice we should use a circuit with a significantly larger maximum slew to avoid the roll-off region.

Lets consider a 16 bit ADC, with C<sub>L</sub> = 30pf, R<sub>L</sub> = 1K and V<sub>EE</sub> = 3.3V from a low noise LDO rather than the USB power line. Our maximum slew with the emitter follower is 6V/usec.  But,  with a 12 bit ADC 10pf and 2K, the maximum slew would be 10V/usec.  If we go for 10 bits, then we might avoid the roll-off region for slew.  The issue with that is that there is still the non-linearity in the response and the precision is not sufficient for the dynamic range of the detector.

So, the approach with a single transistor follower is marginal at best for these parameters.  There are ways to make it better, but at that point you will have come close to reinventing the opamp.  The cost for a dual ADA4807 which is rail-to-rail, and very linear and has a slew rate of 225V/usec, is only &#36;5.
<br>

### Interfacing to an ADC
The present application requires analog to digital conversion at rates from 200KSPS to 1MSPS and between 12 and 16 bit precision depending on your specific needs. This put us in the domain of the SAR type ADC (successive approximation register) [see here](https://www.analog.com/en/resources/analog-dialogue/articles/the-right-adc-architecture.html).  There are some important details to using a SAR type ADC and moreso for our application.  This involves some nuance, so we start from the basics.

#### Spice model for ADC input
The SAR architecture comprises a sample and hold (S-H) circuit followed by a comparator and DAC which are operated by internal logic to implement the successive approximation algorithm.  The S-H circuit is seen by the driving circuitry as the input to the ADC.   In a simplified sense, it can be modeled like the following but with the switch driven by a clock.

<p align="center">
<img src="Images/SimpleSamplingSAR.jpg" width="50%"><br>
</p>

We implement this in a SPICE model as follows. For purposes of illustration, we include an ideal voltage source as the input.  C1 is the sampling capacitor, S1 is the switch that connects C1 to the input, and S1 is controlled by the clock V1.  When S1 opens, the voltage on C1 is converted to a digital representation by the SAR engine.  The time during which S1 is closed, is called the sampling window.
(Values for the internal resistance (Ron) and capacitance (C1) for a given ADC are usually available in its datasheet.)
<div align="center">
<img src="Images/Sampling_ADC_Bare_circuit.jpg" width="75%"><br>
<img src="Images/Sampling_ADC_Bare_traces.jpg" width="75%">
<p align="center" style="margin-left:5em;margin-right:5em">
ADC model with ideal voltage source.<br> Green = input, blue = sampling capacitor, grey = sampling window.
</p>
</div>

#### Factors affecting precision
For n bits of precision and full scale range Vfs, the voltage on C1 at the end of the sampling window has to be within 1 part in 2<sup>n</sup> of Vfs.
The input always has some series resistance, in this case Ron.
Therefore the sampling window has to be at least as long as n &times; ln(2) &times; Ron &times; C1.  

Voltage noise of a capacitor is <i>v<sub>c</sub></i> = &radic;(kT/C). 
For n bits of precision, we need <i>v<sub>c</sub></i> &lt; Vfs/2<sup>n</sup>.
The 30 pF sampling cap shown in the model produces about 11&mu;V of noise and if Vref = 4.096V, then 1 part in 2<sup>16</sup> is 62.5&mu;V

When you select an ADC, make sure to look for these parameters in the table of electrical characteristics or the equivalent circuit in the datasheet.  Also don't forget to look at the graphs for SNR.  Often the SNR quoted in the beginning of the datasheet is less than the whole story.  And don't forget to look at PSRR.  And do follow the guidelines for selecting the voltage reference and for layout.

#### ADC kickback
Kickback describes what happens when the switch closes to connect the input to the driving circuit.

In the following we drive the S-H from a voltage follower instead of the ideal voltage source.  Now when S1 opens or closes we see spikes (circled) on both voltages and in the current through R1. This is the famous "**ADC kickback**". It arises in the current needed by C1 with the sudden change in voltage when the switch closes.

<div align="center">
<img src="Images/Sampling_ADC_circuit.jpg" width="75%"><br>
<img src="Images/Sampling_ADC_traces_circled.jpg" width="75%">
<p align="center" style="margin-left:5em;margin-right:5em">
ADC model driven by OPAMP follower.<br> Green = out, blue = sar cap, grey = sampling window, red = current through R1.
</p>
</div>
 
#### Charge reservoir as solution for kickback
In the often recommended solution for kickback, we provide a charge reservoir in the form of a capacitor in front of the input to the switched capacitor network, as in the following illustration.  Now, when the switch closes, current flows from the charge reservoir, which is replenished on a somewhat slower time scale by the driver (the opamp).

<p align="center">
<img src="Images/SimpleSamplingDriver.jpg" width="50%"><br>
</p>

The following shows the implementation of this scheme in our SPICE model. A cap C2 is added in front of the ADC to act as the charge reservoir for C1.  We see in the traces that charge for C1 now comes from C2 and the voltage on C2 is managed by a much smaller current through R1.  There is no discernible kickback in V(out) nor in the current through R1.

<div align="center">
<img src="Images/Sampling_ADC_RC_circuit.jpg" width="75%">
<br>
<img src="Images/Sampling_ADC_RC_traces.jpg" width="75%">
<p align="center" style="margin-left:5em;margin-right:5em">
ADC model with recommended driver, charge reservoir C2.<br> Green = out, turquoise = adc in, blue = sar cap, grey = sampling window, red = current through R1, orange = current through C2.
</p>
</div>

The charge reservoir and series resistor together look like a low pass filter, but the components are chosen a little differently.
C2 needs to be large compared to C1 and R1 needs to be tuned between the current capacity of the OPAMP and allowing C2 to track the input. We make extensive use of SPICE modeling to check designs for response and precision.

#### Spectral line meets charge reservoir

You may recall our discussion about dV/dt and sharp spectra lines near the top of the README.  Here is what happens when a large dV/dt meets the charge reservoir that we added to support the sampling capacitor in the ADC.   The circuit in this example is a "full feature" single ended model from CCD to ADC.  The input is a pulse, and a little bit extreme with a 2ns rise time.

Notice that we now have a large current through R1 coincident with the leading and trailing edge of the pulse.  The current through C2 is as before.  So, large dV/dt meets cap serving as charge reservoir and produces a new kind of kickback.

<div align="center">
<img src="Images/Sampling_RC_dvdt_effect.jpg" width="75%">
<p align="center" style="margin-left:5em;margin-right:5em">
Effect of dV/dt in charge reservoir.<br> Green = out, turquoise = sar cap, blue = sar cap, grey = sampling window, maroon = current through C2, red = current through R1.
</p>
</div>

The following shows a method for mitigating the new kickback.  We simply slow the pulse a little bit with a low pass filter in the feedback loop.  This has to be tuned somewhat to put the current within the capabilities of the OPAMP but still allow C2 to recover fast enough to meet the design requirements for precision.  We are able to get 18 bit precision in models. Real spectra are less demanding and our precision spec is 16 bits.

<div align="center">
<img src="Images/Sampling_RC_dvdt_mitigated.jpg" width="75%">
<p align="center" style="margin-left:5em;margin-right:5em">
</p>
</div>
<br>
 
### SPICE model for the 16-bit analog front-end and ADC Input

In the preceding sections, we discussed some general concepts about signal conditioning and interfacing to an ADC.  We briefly mentioned that we use a differential signal path to achieve low noise in our mixed signal environment. We have the analog signal from the sensor alongside the gate and clock signals for the sensor, with the analog and voltage reference input to the ADC and its digital interface to the microcontroller.  In this environment, the differential signal path is effectively a prerequisite for meeting our performance requirements in noise and linearity.

The following show our [SPICE model for our analog signal path and ADC input](SPICE/TCD1304DifferentialBuffer.asc) (follow the link to download the LTSpice<sup>TM</sup> file).
This the circuit used in the 16 bit sensor board.
For purposes of "worst case" modeling, we setup the input signal as a short pulse. Calculating and then hand tuning the values for the passives in the charge reservoir system and the FDA feedback loop, we are able to manage the kickback while still achieving convergence to better than 1 part in 16 bits.

<div align="center">
<img src="Images/TCD1304DifferentialBuffer.jpg" width="65%">
<p align="center" style="margin-left:5em;margin-right:5em">
SPICE model for the 16 bit sensor board, analog section.
<br>
Red = sensor, Green = adc inp, turquoise = Cs+ (sar cap), blue = current through R11.
</p>
</div>

<div align="center">
<img src="Images/TCD1304DifferentialBuffer_closeup.jpg" width="65%">
<p align="center" style="margin-left:5em;margin-right:5em">
Convergence of V(Cs+) to input voltage for the 16 bit sensor board.
<br>
Red = sensor, Green = adc inp, turquoise = Cs+ (sar cap).
</p>
</div>

### Gate driver and analog signal integrity

Issues that require careful attention in designing the gate drivers, include the fact of the very large capacitance of the SH gate, the role of this gate in collecting charge from the photodetectors into the readout CCD register, and then an electrical effect in the rest of the circuit wherein noise from the gate drivers appears on the power rails.

#### Current requirements for driving the gates

Recalling the table at the top of the discussion on electrical design, we saw that the shift pin has a capacitance of 600pF.  As we will see in a moment, the shift pulse needs to be driven with a rise time that is short compared to the duration of the shift pulse, generally a factor of 20 can be appropriate.   This means that for a 1 usec shift pulse, we need at least 4V &times; 600 pf/ 50 nsec = 48mA.

A suitable way to drive the gate would look like the following.  We use a SN74LVC1T45 and an 82ohm series resistor.

<p align="center">
<img src="Images/gatedriversketch.jpg" width="50%">
</p>


#### Mitigating noise generated on the power rails
The following shows a SPICE model for the gate drivers. These generate a pulse on their power rails, so we power these from a separate voltage regulator.  The model includes a current limited supply for the LDO with inductor, in place of the filtered current limited 5V supply on the actual board.

<div align="center">
<img src="Images/GateDriversPowerRail_10uf_x1000.jpg" width="65%">
<p align="center" style="margin-left:5em;margin-right:5em">
Gate drivers and pulse generation on the power rails.
<br>
Blue = V(sh), Green is V(icg), Red = (V(ccb)-4.0492) &times; 1000, Grey = I(R6)
</p>
</div>

Note that the trace for the voltage pulse on the supply side of the gate drivers is scaled times 1,000.  Using this model we confirm that the amplitude of the pulse is well within our power supply noise budget for the analog signal path.

## Residual Charge Effects and Mitigation
Now lets take a look at another way in which the gate driver affects performance in the analog section.  The issue we are going to describe now is largely mitigated away by our timing architecture.  However we do provide some level of control, and in any case it is useful to understand something of how this works.

In our earlier discussion of linearity we briefly described the architecture of a simplified notional pixel comprising a photo-detector region and an  element of the analog shift register.  In an approximate sense, we have a three step process; (1) light produces charge in the photo-detector region, (2) pulsing the shift gate moves charge to the shift register, which is then (3) shifted away by clocking the shift register.  But, some charge necessarily remains behind in the photo-detector region.  The quantity depends on material properties, dimensions and temperature and the voltage and duration of the pulse applied to the shift gate.

<div align="center">
<img src="Images/DeviceInternals_shiftout.gif" width="60%">
<p align="center" style="margin-left:5em;margin-right:5em">
Charge collected in the photodetector region is moved to the analog shift register by applying a voltage pulse to the shift gate.
</p>
</div>

Let's see at what this effect can look like in practice.  The following figure is collected with a timing generator coded into a second Teensy board.  We use this second board to generate a frame trigger for our spectrometer with the LED turned on for every other frame.  For these data we use the spectrometer design described above with our 16 bit board and Teensy 4.0 controller,  These are 20 msec exposures with the shift gate driven at 4V for 1 usec for one pulse per frame.  Whether the LED is on for 17 msec or 4msec, we obtain a similar residual charge in the frame after the LED is off.  In other words, for both exposure levels, the first pulse on the shift gate removes the majority of the charge collected in the photo-detector and leaves us with a similar level of residual charge for the next frame.

<div align="center">
<img src="Images/GreenLEDOnOff.jpg" width="75%">
<p align="center" style="margin-left:5em;margin-right:5em">
Spectra with LED on (blue curve) for (a) 17 msec or (b) 4 msec, each immediately followed by a second frame with LED off (orange curve). All frames are  20 msec exposures with no clearing pulses.  The single shift gate pulse at the end of the exposure removes most of the charge and leaves a similar level of residual charge at about 1000 ADU (gain ~ 1e&minus;/ADU).
</p>
</div>
<br>

The following figure shows the residual carry-over as a function of the width of the pulse applied to the shift gate at each of several voltages. This data was collected using our analog board to allow us to vary the voltage applied to the shift gate. We show the fit to an exponential for each voltage.  The floor and exponential follow voltage.  The time constant of the driving circuit is 600pf &times; 100 ohm = 60nsec for the analog board. We see that at 4V the residual charge plateaus by 1usec.

<div align="center">
<img src="Images/Carryover_time_voltage_Volts.jpg" width="65%">
<p align="center" style="margin-left:5em;margin-right:5em">
Residual charge is reduced with increasing shift gate pulse width and voltage.
</p>
</div>

Based on our conceptual model for the pixel we might expect the residual charge floor to follow a "Boltzmann" like curve in the applied voltage.  The next figure shows the floor from the above study versus the voltage of the shift gate pulse.  We see that it does indeed follow a simple exponential in voltage. Drive voltages of 4-5V leave a residual in the range of 6-10 mV or 300-480e<sup>&minus;</sup> which is about 7-12 times dark/read noise.

<div align="center">
<img src="Images/FloorVsVoltageVolts.jpg" width="65%">
<p align="center" style="margin-left:5em;margin-right:5em">
The residual charge floor following a single pulse versus shift gate voltage with fit to a Boltzmann.
</p>
</div>

So far we see that the first pulse ending the exposure removes most of the charge collected in the photodetector leaving a small residual charge.  We know that under dark conditions we eventually see only baseline, i.e. dark noise.  In other words, while the charge collected in the photo-detector region is sufficiently large redistribution under the applied shift gate field is fast.  The self-field evidently helps remove the charge.  But then at small levels of charge we are left with a slower process.  Nonetheless, it is still diffusion under an applied field. We can derive a simple model for that process as follows.

We assume shift-gate (SH) drive voltage, pulse duration, inter-pulse period, temperature, and incident light intensity are all constant. We start with a residual charge <em>q</em><sub>0</sub> in the photodetector. With the next SH pulse, a fraction <em>R</em> is transferred ("readout") to the analog shift register, leaving <em>(1-R)</em> behind:

<div align="center">
Charge read out: <em>R</em> <em>q</em><sub>0</sub>
</div>
<div align="center">
Charge remaining in pixel: (1-<em>R</em>) <em>q</em><sub>0</sub>
</div>

Over the next exposure interval &Delta;<em>t</em>, an additional charge <em>q</em><sub>&Delta;</sub> integrates, so before the second readout we have

<div align="center">
<em>q</em>(1) = (1-<em>R</em>) <em>q</em><sub>0</sub> + <em>q</em><sub>&Delta;</sub>
</div>

Iterating the retention factor across cycles gives the charge in the well prior to the <em>N</em>-th readout:

<div align="center">
<em>q</em>(<em>N</em>-1) = (1-<em>R</em>)<sup><em>N</em>-1</sup> <em>q</em><sub>0</sub> + &Sigma;<sub><em>n</em>=0..<em>N</em>-2</sub> (1-<em>R</em>)<sup><em>n</em></sup> <em>q</em><sub>&Delta;</sub>
</div>

Since 1-<em>R</em> &lt; 1, the geometric series converges and the readout signal takes the form

<div align="center">
<em>S</em>(<em>N</em>) = <em>R</em> (1-<em>R</em>)<sup><em>N</em>-1</sup> (<em>q</em><sub>0</sub> - <em>q</em><sub>&Delta;</sub>) + <em>q</em><sub>&Delta;</sub>
</div>

In practice, besides the single-rate recursion we treated so far, we also need to allow for additional detrapping processes with slower components. As an empirical approximation we add a thermal-like decay factor:

<div align="center">
<em>S</em>(<em>N</em>) = <em>R</em> (1-<em>R</em>)<sup><em>N</em>-1</sup> (<em>q</em><sub>0</sub> - <em>q</em><sub>&Delta;</sub>) + <em>q</em><sub>&Delta;</sub> e<sup>-&gamma;(<em>N</em>-1)</sup>
</div>

Let's see if the model works. We collected data sets as above using a green LED with our 16 bit sensor board and Teensy 4 controller, and varied the number of pulses to the shift gate, each pulse is 4V and 1usec.  The following figure shows the residual carry-over versus the number of pulses to the shift gate for different values of the LED "on" time and different periods of the shift gate.  We fit each of these to our model.  We see that the curves are largely insensitive to the initial intensity and pulse period, R ranges from 0.44 to 0.54 and γ ranges from 0.082 to 0.10.  For these values, the residual charge carry-over signal should fall below dark noise within 20 pulses of the shift gate.

<div align="center">
<img src="Images/ResidualElectronsVsPulses_CLK1.0usec_Period10usec_20.jpg" width="65%">
<p align="center" style="margin-left:5em;margin-right:5em">
Residual charge (ghosting) as a function of number shift pulses fit to our model.
</p>
</div>

For confirmation, the following shows a full scale exposure followed by 20 clearing pulses and the "off" frame, collected as above.  As predicted, the residual charge signal is indeed under the dark noise.

<div align="center">
<img src="Images/GreenLED_17ms_period1e-05secs_clk1e-06secs_CP20.jpg" width="65%">
<p align="center" style="margin-left:5em;margin-right:5em">
Residual charge clearance following a full scale, as above (a) LED on and (b) the LED "off" frame following the "on" frame and 20 clearing pulses, 4V, width 1usec, period 10usec.
</p>
</div>

### Metrology and residual charge clearance

Effective residual charge clearance means that each exposure begins with a fresh detector; we no longer have an effectively unpredictable offset from the slow to release charges left over from the previous readout. But there is a flip side; the first charges produced in an exposure go to trap filling. So again we have an offset.  But now the offset depends on the number of traps in the silicon (and consequently temperature, bias, and clearing history). And quantitative measurements begin only after trap filling.  Consequently, effective residual charge clearance is an important part of obtaining a deterministic result.

The following data are collected in "pulse mode" with frames launched by the programmable interrupt timer (PIT).  The firmware in this mode, allows us to set the number and period of clearing pulses prior to each exposure. This is an early data set in our work with the TCD1304, collected using an optical fiber (200 µm) rather than with a NA-matching lens and 50 µm slit.  However the effect we want to describe is largely independent of optics.

The figure on the left (a) shows spectra collected with 10 clearing pulses.  The figure on the right (b) was collected with 0 clearing pulses.  With 10 clearing pulses (a) we have a repeatable baseline. Setting clearing pulses to 0 in (b) results in an exposure-dependent inter-line pedestal.

<div align="center">
<img src="Images/CFL_PIT_clearance_spectra_260329.jpg" width="90%">
<p align="center" style="margin-left:5em;margin-right:5em">
CFL spectra with 200 µm fiber, collected with 10 clearing pulses (a) and with no clearing pulses (b).
</p>
</div>

The next figures show peak intensity versus exposure time, again with 10 clearing pulses in (a) and 0 clearing pulses in (b).  With even 10 clearing pulses (a), there is a visible low-exposure threshold before the peaks rise to a linear trajectory.  With no clearing pulses (b), the inter-frame carry-over lifts the low-end response and masks the behavior.

<div align="center">
<img src="Images/CFL_PIT_clearance_linearity_260329.jpg" width="90%">
<p align="center" style="margin-left:5em;margin-right:5em">
CFL peak height versus exposure time with 200 µm fiber, collected with 10 clearing pulses (a) and with no clearing pulses (b).
</p>
</div>

Effective residual charge clearance puts the detector in a deterministic starting state for each exposure: any low-intensity trap-filling offset belongs strictly to the current frame. Without effective clearance, the low-intensity response depends on prior frames through inter-frame carry-over, making it much harder to trust where the linear regime begins in sensitive measurements such as Raman spectroscopy ([also see the INL behaviors here](#comparison-to-a-widely-used-commercial-spectrometer)).

### Summary and firmware controls

Mitigating residual charge requires adequate shift-gate drive (voltage, current, and pulse width) paired with either idling between exposures in PLM mode or clearing pulses in PIT mode. Both modes are implemented in firmware to preserve deterministic timing across timed and interrupt-driven operation.


## Further details of CCDs and ADCs

In this section we revisit the CCD and ADC to fill in some of details and implement a few tricks that enable us to achieve the metrics that we listed at the top of the README.   So far, we learned how to design an analog front end capable of linear low noise response in a mixed signal environment and interface it to an ADC, we learned how to drive the gates, and we learned how to clear residual charge.  The next part involves the stop and go operation of the ADC and the interaction between its reference voltage system and the gate systems in the CCD.  These effects are small thanks to our use of separate power busses and cuts in the ground plane. But to get to 0.2% INL requires one more step, or actually, two.

### CCD readout
Let's see how the CCD readout works and what that means for our ADC.  We saw in the preceding how charges move from the pixel to the analog shift register.  Now we have to move charge along the shift register to the sensor output.  We know from the datasheet that we need to drive 4 cycles in the master clock for each pixel we read from the sensor.  So, this  is the classic 4-phase potential well shift method.  The following illustration shows how this works.

In (a) the upper part of the illustration, the shift register has a pattern of four electrodes per pixel, &phi;<sub>1</sub>, &phi;<sub>2</sub>, &phi;<sub>3</sub>, and &phi;<sub>4</sub>.  The pattern repeats for every pixel along the length of the CCD shift register.  The trick is to form a well under several adjacent electrodes and advance the edges one at a time.  We see this in (b), at t1 we have the well under three electrodes, at t2 the left edge moves, at t3 the right edge moves, and then repeat.  The timing to accomplish this is shown in (c).  This is sometimes described as a peristaltic pump for charge.  Charge Transfer Efficiency (CTE) along the array is very high even after repeating this 3694 times to read the entire array.

<div align="center">
<img src="Images/CCD-4cycle-diagram-annotated.jpg" width=60%>
<p align="center" style="margin-left:5em;margin-right:5em">
4-Cycle CCD charge shift register; (a) electrode pattern, (b) "peristaltic" charge transfer and (c) clocking sequence.
Homework #1:  What is the next pattern at t4 in (b).  Homework #2: Show how (c) gives rise to (b).
</p>
</div>

At end of the CCD charge shift register, we have to hold the charge for four clock cycles on a sample and hold capacitor and convert it to a voltage.  The classic circuit for this is shown in the following [as described in the classic paper by J R Janesick et al, Opt Eng 26(8) pp 692-714 (1987)].  (Toshiba shows this as a black box with a 0.5K resistor in series with the output.)  Negative charge carriers (blue) come from the end of the shift register on to the capacitor.  An N-MOSFET follower then gives us a voltage at the output pin.  The other MOSFET resets the capacitor to <em>V</em><sub>os</sub> between pixels.  The output waveform from the datasheet is shown in the lower right corner and we now understand why the output is a negative going voltage from a positive <em>V</em><sub>os</sub>.

<div align="center">
<img src="Images/CCD-output-stage-with-output.jpg" width=50%>
<p align="center" style="margin-left:5em;margin-right:5em">
Classic CCD sensor output stage, dual mosfet follower and reset. 
</p>
</div>

For convenience, here is a sketch of the first stage in our analog front end circuit where we convert the sensor output to a differential pair.  We use two OPAMPs (or a dual package) with one configured as a follower and the second as a shift and invert.

<p align="center">
<img src="Images/AFE-single-differential-conversion.jpg" width="40%">
</p>

Now let's look at the timing for reading the CCD output.  The following scope screen shows the master clock (CLK) on channel 1 (yellow), the integration clear gate (ICG) on channel 2 (blue), the positive copy of the CCD output signal on channel 3 (purple) and the conversion start (CNVST) signal to the ADC on channel 4 (green).  This is a four channel scope so we don't have a lead for the shift gate. But, it is the combined SH & ICG that starts the readout. As described above, we have a new pixel at the leading edge of every fourth clock pulse. The CNVST is timed to start the SAR at just 100nsecs before the next clock at end of the pixel.  We will see why this is important in the next section.

<div align="center">
<img src="Images/TCD1304_Timings_Output_2.jpg" width=50%>
<p align="center" style="margin-left:5em;margin-right:5em">
Scope trace, inverted-shifted sensor output purple, CNVST green, ICG blue, and master clock yellow.  A new pixel arrives at every fourth clock. CNVST is timed to start the SAR  just before the next clock.
</p>
</div>

### ADC internals

Now, let's take a look at what is happening inside the ADC and learn why the CNVST timing that we just described in the preceding section is important.  Here is a model for what is inside of a typical SAR type ADC.  Whereas earlier we showed an equivalent circuit with a single sampling capacitor, the actual circuit for an <em>n</em>-bit SAR involves a bank of capacitors of values <em>C</em><sub>0</sub> through <em>C<sub>n</sub></em> = 2<sup><em>n</em>&minus;1</sup> <em>C</em><sub>0</sub>. The sampling switch is still with us, and labeled "S" in the diagram but it also involves switches on each of the capacitors.

<div align="center">
<img src="Images/ADC-DAC.jpg" width=50%>
<p align="center" style="margin-left:5em;margin-right:5em">
Sketch of ADC internals with DAC and successive approximation engine.
</p>
</div>

 Here is how it works.

- Step 1: "S" is closed and all of the capacitors are switched onto <em>V</em><sub>in</sub>.  The capacitors charge up to a total <em>Q</em> = <em>C</em><sub>total</sub> &times; <em>V</em><sub>in</sub>.  The top plate is at ground and so the charge is actually &minus;<em>Q</em>.
- Step 2: At the conversion start signal, "S" opens and the negative charge is trapped on the top plate.
- Step 3: The SAR logic begins, the bottom plate switches are flipped one by one to <em>V</em><sub>ref</sub>.  At each step the voltage on the top plate becomes <em>V</em><sub>+</sub> = &minus;<em>V</em><sub>in</sub> + <em>V</em><sub>ref</sub>&Sigma;<sub><em>m</em></sub> <em>a<sub>m</sub></em>/2<sup><em>m</em></sup>,  where <em>a<sub>m</sub></em> = 1,0 depending on the switch position.  The comparator detects this as greater than or less than 0, leaves the switch set or not accordingly, and moves to the next switch.

(The above is sufficient for the present discussion. As an exercise, the reader can try to invent a scheme to accomplish this with a single ended supply or a differential input.)

For a 4 bit ADC, the process might look something like this.  Notice that the internal clock for the ADC SAR engine has to run at least as fast as the number of bits n times the sample rate.

<div align="center">
<img src="Images/Successive-approximation_ADC_example_working_value_1.jpg" width=50%>
<p align="center" style="margin-left:5em;margin-right:5em">
SAR engine stepwise determination of a digital representation.<br>
From https://en.wikipedia.org/wiki/File:Successive-approximation_ADC_example_working_value_1.svg<br>Public Domain via CC0 1.0.
</p>
</div>

### Voltage reference stability: Virtual buffering
It is easy to see that the output from the SAR is going to depend on the <em>V</em><sub>ref</sub>, and that there can be a sizable kickback in the circuit that supplies <em>V</em><sub>ref</sub> especially when the switch closes to connect <em>V</em><sub>ref</sub> to the first capacitor (the largest one in the array).  Added to that, some ADCs go into standby or power down and then wake up on the first CNVST pulse.  That is a less ideal situation for our case involving a CCD where we alternate between exposure and readout.  Buffering the reference voltage would provide some mitigation for this.  But a more complete solution - idling the CNVST between readouts - can act as a virtual buffer to provide electrical as well as thermal stability with the ADC in its ready to go state.

Proof is in the pudding.  Here is the "before and after" implementing a CNVST idle engine.  This is the ADC output converted to voltage scale at the sensor for easy comparison to our noise data. The <em>x</em> axis is time as pixel number <em>n</em> &times; 4 &times; clock period. Without idling the CNVST, we see ringing.  When we idle the CNVST, the ringing disappears.  We will come back to this when we present the timing engine.

<div align="center">
<img src="Images/RingingResolution.jpg" width=60%>
<p align="center" style="margin-left:5em;margin-right:5em">
Wakeup ringing in the ADC is resolved by idling the CNVST. (a) Ringing appears on exiting standby. (b) No ringing with the CNVST pin idling to maintain stability in the voltage reference system. Then CNVST is re-synchronized to the master clock during the ICG pulse.
</p>
</div>

### CCD-ADC interaction: When to SAR and when not to SAR
In the above we see that moving charge along the CCD register to the output entails driving four sets of gates times 3694 pixels.  The input is the master clock but this is a logic input, internally the device is driving four large capacitances.  They are driven in pairs, &phi;<sub>1</sub> goes high when &phi;<sub>3</sub> goes low, etc.  But nonetheless and unavoidably some of this appears on the power and ground planes.  And that is a path to effect the result produced by the SAR if it is in the midst of a conversion when the next shift gate happens. Again "proof is in the pudding".

The following shows the residuals from fitting a series of intensities and exposures times from a comparatively stable green LED, under two settings for the timing of the CNVST relative to the clock, -100nsec and -300nsec. The SAR runs until 700 nsecs following the CNVST pulse and we are running the CCD from a 600nsec clock.

In the first graph the CNVST pulse occurs at 100 nsecs prior to the next clock at the end of the pixel's 4 clock cycle.  The last bits in the SAR conversion may overlap the second clock pulse, but the lower bits are also closer to the noise floor. So we refrain from drawing conclusions from the rise at low intensity.

In the second condition, the CNVST pulse is positioned 300 nsec prior to the clock.  Here we do see a significant hump in the residuals and it is easy to imagine how it might reflect a disturbance from the CCD clock.  We find that this is a repeatable result.

<div align="center">
<img src="Images/CNVST_Timing_INL_6e-07sec_4000_well.jpg" width=50%>
<p align="center" style="margin-left:5em;margin-right:5em">
Residual error as a function of well usage, with CNVST at -100nsec and -300nsec relative to the pixel transition.
</p>
</div>

## Orchestration and the "Idling Engine" State Machine
To achieve nanosecond-level determinism, eliminate the “ghosting” artifacts common in CCD systems, and achieve stable linear response in the complete path from sensor to ADC, this architecture—rather than relying on simple software-triggered loops—instead utilizes a Hardware-Locked State Machine based on the i.MX RT1062’s FlexPWM modules.

### Deterministic Execution vs. Software Latency

In traditional microcontroller-based spectrometers, the timing of the conversion start (CNVST) and the CCD gate signals (SH, ICG) is often subject to interrupt latency or firmware "jitter." This results in inconsistent pixel-to-pixel integration times and baseline drift.

Our approach utilizes the "Idling Engine" concept: the timing engines run continuously. When a capture is initiated, rather than starting a "cold" set of clocks, the system transitions from a virtual buffer and high-speed charge-clearing state to a phase-locked readout sequence. This ensures:

- Thermal and Electrical Equilibrium: The system remains in a constant state, avoiding the "first pixel" and "first frame" transients common in systems that start/stop clocks intermittently.

- Phase-Locked Sampling: Sampling occurs with a constant phase relationship relative to the shift clock. This allows the signal to settle reliably to within 1 LSB while ensuring the ADC conversion avoids contamination by switching transients.

- Precise Exposure Control: Exposure timing is hardware-locked and tightly controlled across the full dynamic range of the instrument.
    
### Implementation

The system utilizes four submodules of a single FlexPWM module to implement the CLK, SH, ICG, and CNVST signals, with dedicated state engines managing the transitions. The following flowcharts document the initiation and hand-off logic for these engines.

<div align="center">
<img src="Images/Start-logic_flowchart.jpg" width=90%>
<p align="center" style="margin-left:5em;margin-right:5em">
Start logic supports command triggered initiation.
</p>
</div>

<div align="center">
<img src="Images/SH_ISR_flowchart.jpg" width=40%>
<p align="center" style="margin-left:5em;margin-right:5em">
The shift gate ISR serves as the exposure and SH idle controller with hand-off to ICG to initiate readout.
</p>
</div>

<div align="center">
<img src="Images/ICG_ISR_flowchart.jpg" width=40%>
<p align="center" style="margin-left:5em;margin-right:5em">
The integration clear gate ISR occurs only at the end of an exposure, on the leading edge sets up the CNVST signal and readout and launches the readout on the trailing edge.
</p>
</div>

<div align="center">
<img src="Images/CNVST_ISR_flowchart.jpg" width=90%>
<p align="center" style="margin-left:5em;margin-right:5em">
The conversion start ISR fires for each pixel to assert the CNVST pin and command a 16 bit read over SPI, and implements the logic and actions for end of frame and end of frameset.
</p>
</div>

The resulting idle patterns are shown in the following. Note the resynchronization of the CNVST signal (green) prior to start of readout initiated from the ICG (blue) and the idle pattern in SH (purple) suspended during exposure and again during readout.  The clock signal (yellow) runs on the scale of MHz while the display on the scale of 100KHz.

<div align="center">
<img src="Images/TCD1304_Timings_Idling_2.jpg" width=40%>
<p align="center" style="margin-left:5em;margin-right:5em">
CNVST and SH idle signals maintained by the FlexPWM and state engines.
</p>
</div>






***


## Appendix A - Quick command list

The following is a subset of the commands implemented in the TCD1304 firmware and in the Python user utility (indicated as CLI).  Enter the command "help" for a more complete listing and consult the source code for further information.
<br>

<p align="center">
<b>Quick command reference </b><br>
See <b>help</b> for more details.
</p>

<table>
  <thead>
    <tr>
      <th align="left">Level</th>
      <th align="left">Command / Sequence</th>
      <th align="left">Technical Context</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td><b>High-Level (Automated)</b></td>
      <td><code>read [n] [exp]</code></td>
      <td><b>PIT Mode:</b> Executes <i>n</i> frames back-to-back with deterministic hardware timing. (2 arguments).</td>
    </tr>
    <tr>
      <td></td>
      <td><code>read [n] [exp] [int]</code></td>
      <td><b>Pulse Loop Mode (PLM):</b> Executes <i>n</i> frames with a defined interval between starts. (3 arguments).</td>
    </tr>
    <tr>
      <td></td>
      <td><code>trigger [n] [exp] [int]</code></td>
      <td>Arms the system for a hardware trigger. Uses the same argument logic as <code>read</code>.</td>
    </tr>
    <tr>
    <td></td>
    <td></td>
    <td></td>
    </tr>
    <tr>
      <td><b>Intermediate (Orchestrated)</b></td>
      <td><code>setup pulse [clk sh offset icg offset] </code></td>
      <td>Explicitly configure individual pulse sequence.</td>
    </tr>
    <tr>
      <td></td>
      <td><code>setup pit exp [n [offset]]] </code></td>
      <td>Explicitly configures PIT registers for high-precision, back-to-back pulse sequences.</td>
    </tr>
    <tr>
      <td></td>
      <td><code>setup pulse loop [exp] [int] [n] [clk sh offset icg offset period]</code></td>
      <td>Explicitly configure pulse loop mode acquisition.</td>
    </tr>
    <tr>
      <td></td>
      <td><code>start</code> / <code>wait</code> / <code>stop</code></td>
      <td>Lifecycle control. Use <code>wait</code> for script synchronization in <code>@filename</code> execution.</td>
    </tr>
    <tr>
    <td></td>
    <td></td>
    <td></td>
    </tr>
    <tr>
    <td></td>
    <td></td>
    <td></td>
    </tr>
    <tr>
      <td><b>Configuration</b></td>
      <td><code>set clock [seconds]</code></td>
      <td>Sets the master clock period (e.g., <code>0.0000004</code> for 2.5MHz operation).</td>
    </tr>
    <tr>
      <td></td>
      <td><code>configure timing [name val ...]</code></td>
      <td>Override timing parameters clk period, gate durations and offsets ... (see help)</td>
    </tr>
    <tr>
      <td></td>
      <td><code>configure clearing pulse [n [period]]</code></td>
      <td>Defines SH pulses between frames in PIT mode to flush residual charge and mitigate ghosting.</td>
    </tr>
    <tr>
      <td></td>
      <td><code>configure trigger</code></td>
      <td>Defines pin, edge (rising/falling/change), and pull-up/down logic.</td>
    </tr>
    <tr>
    <td></td>
    <td></td>
    <td></td>
    </tr>
    <tr>
    <td></td>
    <td></td>
    <td></td>
    </tr>
    <tr>
      <td><b>System/Low level</b></td>
      <td><code>flexpwm [submod|mask] [ops]</code></td>
      <td>Lower level access to the flexpwm module (see help flexpwm)</td>
    </tr>
    <tr>
      <td></td>
      <td><code>pins</code></td>
      <td>Print configured digital I/O pin usage</td>
    </tr>
    <tr>
      <td></td>
      <td><code>set pin n val</code></td>
      <td>Set pin n <b>high|low|output|pullup|pulldown|nopull|input</b></td>
    </tr>
    <tr>
      <td></td>
      <td><code>pulse pin n usecs</code></td>
      <td>Toggle pin n for usecs and toggle back</td>
    </tr>
    <tr>
      <td></td>
      <td><code>toggle pin n</code></td>
      <td>Toggle pin n</td>
    </tr>
    <tr>
      <td></td>
      <td><code>read pin n</code></td>
      <td>Read and report pin n as high or low</td>
    </tr>
    <tr>
      <td></td>
      <td><code>adcs n</code></td>
      <td>Read the first n analog inputs</td>
    </tr>
    <tr>
      <td></td>
      <td><code>version</code></td>
      <td>Show firmware version information</td>
    </tr>
    <tr>
      <td></td>
      <td><code>configuration</code></td>
      <td>Show hardware configuration, number of pixels, sensor type, etc</td>
    </tr>
    <tr>
      <td></td>
      <td><code>[store] coefficients [a0 a1 a2 a3]</code></td>
      <td>Store/report coefficients for wavelength, or other units</td>
    </tr>
    <tr>
      <td></td>
      <td><code>[store] units [string(<8chr)]</code></td>
      <td>Store/report units for the coefficients</td>
    </tr>
    <tr>
      <td></td>
      <td><code>[store|set|erase] gain [val]</code></td>
      <td>Store, report, or erase front-end gain (&gt; 0) in EEPROM and update scaling</td>
    </tr>
    <tr>
      <td></td>
      <td><code>[store] identifier [string(<64ch)]</code></td>
      <td>Store/report identifier string for this unit</td>
    </tr>
    <tr>
      <td></td>
      <td><code>temperature</code></td>
      <td>Report CPU temperature</td>
    </tr>
    <tr>
      <td></td>
      <td><code>reboot</code></td>
      <td>Commands a controller reboot</td>
    </tr>
    <tr>
    <td></td>
    <td></td>
    <td></td>
    </tr>
    <tr>
    <td></td>
    <td></td>
    <td></td>
    </tr>
    <tr>
      <td><b>Python CLI</b></td>
      <td><code>add all [after n]</code></td>
      <td>Add data frames to a single frame (omitting first n frames)</td>
    </tr>
    <tr>
      <td></td>
      <td><code>add ensemble</code></td>
      <td>Add data frames collating by frame number</td>
    </tr>
    <tr>
      <td></td>
      <td><code>clear</code></td>
      <td>Clear acquired data frames and busy flag</td>
    </tr>
    <tr>
      <td></td>
      <td><code>save filespec</code></td>
      <td>Save acquired data frames to disk file</td>
    </tr>
    <tr>
      <td></td>
      <td><code>help [key]</code></td>
      <td>Display help text</td>
    </tr>
    <tr>
      <td></td>
      <td><code>@filespec [args]</code></td>
      <td>Execute commands from diskfile, args available as batchpars[]</td>
    </tr>
    <tr>
      <td></td>
      <td><code>!command</code></td>
      <td>Shell command</td>
    </tr>
    <tr>
      <td></td>
      <td><code>[lpar]=[rpar]</code></td>
      <td>Execute as a line of python code using exec() or with only '=' list namespace</td>
    </tr>
    <tr>
      <td></td>
      <td><code>for a in [0,1,2]: @testscript "%.2f"%(a_)</code></td>
      <td>Loop command</td>
    </tr>
    <tr>
      <td></td>
      <td><code>quit|exit|ctrl-c</code></td>
      <td>Quit and exit the Python TCD1304Controller program</td>
    </tr>
  </tbody>
</table>


***

## Appendix B - Firmware command list

The following lists are generated by Gemini(TM) from the firmware source codes. These lists are provided with the usual caveats, that AIs can make mistakes.

<h2>1. High-Level Commands (Acquisition, Timing, Triggers &amp; Readout)</h2>
<table>
  <thead>
    <tr>
      <th>Command Syntax</th>
      <th>Parameters / Options</th>
      <th>Behavior / Effect</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td><code>set clock &lt;clk_period&gt; [sub_clock]</code> / <code>set clk ...</code></td>
      <td><code>clk_period</code> (float, sec), optional <code>sub_clock</code> (float, sec)</td>
      <td>Updates pulse/clock timing parameters via <code>set_pulse_parameters()</code> and prints pulse parameters.</td>
    </tr>
    <tr>
      <td><code>configure timing ...</code> / <code>configure read ...</code></td>
      <td><code>clk &lt;val&gt;</code>, <code>period &lt;val&gt;</code>, <code>sh|icg|cnvst offset|duration &lt;val&gt;</code></td>
      <td>Parses individual timing fields via <code>strTimings()</code> and prints pulse parameters.</td>
    </tr>
    <tr>
      <td><code>set delay &lt;secs&gt;</code></td>
      <td><code>secs</code> (float)</td>
      <td>Sets <code>pit_delay_secs</code> and prints pulse parameters.</td>
    </tr>
    <tr>
      <td><code>read offset</code></td>
      <td>None</td>
      <td>Measures and reports electronic ADC offset via <code>read_adc_offset()</code>.</td>
    </tr>
    <tr>
      <td><code>read &lt;exposure&gt; [nostart]</code></td>
      <td><code>exposure</code> (float, sec), optional <code>nostart</code></td>
      <td>Configures/starts a single-frame read via <code>tcd1304device.read(...)</code>.</td>
    </tr>
    <tr>
      <td><code>read &lt;nframes&gt; &lt;exposure&gt; [nostart]</code></td>
      <td><code>nframes</code> (uint), <code>exposure</code> (float, sec), optional <code>nostart</code></td>
      <td>Configures/starts a multi-frame timed single-pulse read via <code>tcd1304device.read(...)</code>.</td>
    </tr>
    <tr>
      <td><code>read &lt;nframes&gt; &lt;exposure&gt; &lt;interval&gt; [nostart]</code> / <code>read frames ...</code></td>
      <td><code>nframes</code> (uint), <code>exposure</code> (float, sec), <code>interval</code> (float, sec), optional <code>nostart</code></td>
      <td>Configures/starts a fast pulse-loop frame sequence via <code>tcd1304device.read(...)</code>.</td>
    </tr>
    <tr>
      <td><code>start read</code></td>
      <td>None</td>
      <td>Starts a previously configured read via <code>tcd1304device.start_read()</code>.</td>
    </tr>
    <tr>
      <td><code>trigger &lt;nframes&gt; &lt;exposure&gt; [&lt;interval&gt;] [nostart]</code> / <code>trigger read ...</code></td>
      <td>Optional <code>ntriggers</code> (uint), <code>nframes</code> (uint), <code>exposure</code> (float, sec), optional <code>interval</code> (float, sec), optional <code>nostart</code></td>
      <td>Configures/starts a triggered frame or frameset acquisition via <code>tcd1304device.triggered_read(...)</code>.</td>
    </tr>
    <tr>
      <td><code>start trigger</code></td>
      <td>None</td>
      <td>Sends header and arms trigger interrupts via <code>start_triggers()</code>.</td>
    </tr>
    <tr>
      <td><code>stop trigger</code></td>
      <td>None</td>
      <td>Disables trigger interrupts via <code>stop_triggers()</code>.</td>
    </tr>
    <tr>
      <td><code>configure trigger [args...]</code></td>
      <td><code>pin &lt;n|sync|busy|trigger&gt;</code>, <code>pullup|pulldown|nopull|input</code>, <code>rising|falling|change</code></td>
      <td>Stops active triggers, applies trigger pin/edge/pull settings via <code>strTrigger()</code>, and prints trigger setup.</td>
    </tr>
    <tr>
      <td><code>wait [read|triggered read|trigger|pit|timer|pulse|flexpwm] [timeout [timestep]] [interruptible|not interruptible] [verbose|not verbose]</code></td>
      <td>Optional mode, <code>timeout</code> (float), <code>timestep</code> (float), flags</td>
      <td>Waits on the selected acquisition/timer/PWM state (defaults to <code>wait_trigger</code> then <code>wait_read</code> when no mode is given).</td>
    </tr>
    <tr>
      <td><code>set frame counts &lt;nframes&gt; [nframesets]</code> / <code>set frameset counts &lt;nframesets&gt;</code></td>
      <td><code>uint</code> counts</td>
      <td>Sets <code>frame_counts</code> and/or <code>frameset_counts</code> on <code>tcd1304device</code>.</td>
    </tr>
    <tr>
      <td><code>set sync on|off</code> / <code>set sync enable|not enable</code></td>
      <td>Boolean enable</td>
      <td>Enables or disables <code>tcd1304device.sync_enabled</code>.</td>
    </tr>
    <tr>
      <td><code>print counters</code> / <code>print setup</code></td>
      <td>None</td>
      <td>Prints pulse/frame counters or current device timing/parameter setup.</td>
    </tr>
    <tr>
      <td><code>stop</code> / <code>stop all</code></td>
      <td>None</td>
      <td>Stops active device operations via <code>tcd1304device.stop_all()</code>.</td>
    </tr>
  </tbody>
</table>

<h2>2. Mid-Level Commands (Pulse, Pulse Loop, PIT Timer, Clock &amp; Submodule Setup)</h2>
<table>
  <thead>
    <tr>
      <th>Command Syntax</th>
      <th>Parameters / Options</th>
      <th>Behavior / Effect</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td><code>setup pulse [&lt;clk&gt; &lt;sh_w&gt; &lt;sh_off&gt; &lt;icg_w&gt; &lt;icg_off&gt;] [nframes [nframesets]]</code> / <code>setup tcd1304 pulse ...</code></td>
      <td>Timing floats (sec, or <code>clk &gt;= 0.8E6</code> treated as Hz), optional <code>nframes</code> &amp; <code>nframesets</code> (<code>uint</code>)</td>
      <td>Configures single-pulse FlexPWM mode via <code>tcd1304device.setup_pulse(...)</code> (defaults to configured timings).</td>
    </tr>
    <tr>
      <td><code>start pulse</code> / <code>stop pulse</code></td>
      <td>None</td>
      <td>Launches a single pulse via <code>pulse_start()</code> or stops FlexPWM via <code>flexpwm_stop()</code>.</td>
    </tr>
    <tr>
      <td><code>configure clearing pulses [n [period]]</code></td>
      <td><code>n</code> (<code>uint</code>), optional <code>period</code> (float, sec)</td>
      <td>Sets <code>sh_clearing_counts</code> and <code>sh_clearing_period_secs</code> for pre-exposure SH charge clearing.</td>
    </tr>
    <tr>
      <td><code>setup pulse loop [&lt;exp&gt; &lt;interval&gt; &lt;nframes&gt;] [&lt;clk&gt; &lt;sh_w&gt; &lt;sh_off&gt; &lt;icg_w&gt; &lt;icg_off&gt; &lt;period&gt;] [nframesets]</code> / <code>setup pulse_loop ...</code> / <code>setup tcd1304 pulse loop ...</code></td>
      <td>Exposure, interval, <code>nframes</code>, timing floats, optional <code>nframesets</code></td>
      <td>Configures continuous/looped pulse mode via <code>tcd1304device.setup_pulse_loop(...)</code>.</td>
    </tr>
    <tr>
      <td><code>start pulse loop</code> / <code>arm pulse loop</code> / <code>stop pulse loop</code></td>
      <td>None</td>
      <td>Starts (<code>pulse_loop_start()</code>), arms (<code>pulse_loop_arm()</code>), or stops (<code>pulse_loop_stop()</code>) the pulse loop.</td>
    </tr>
    <tr>
      <td><code>setup timer &lt;exposure&gt; [nframes [offset]]</code> / <code>setup pit ...</code></td>
      <td><code>exposure</code> (float, sec), optional <code>nframes</code> (<code>uint</code>), optional <code>offset</code> (float, sec)</td>
      <td>Configures the Periodic Interrupt Timer (PIT) via <code>tcd1304device.setup_pit(...)</code> (requires prior <code>setup pulse</code>).</td>
    </tr>
    <tr>
      <td><code>begin timer</code> / <code>start timer</code> / <code>stop timer</code> (and <code>... pit</code> equivalents)</td>
      <td>None</td>
      <td>Calls <code>begin_pit()</code>, <code>pit_start()</code>, or <code>stop_pit()</code> on <code>tcd1304device</code>.</td>
    </tr>
    <tr>
      <td><code>setup trigger [ncounts]</code></td>
      <td>Optional <code>ncounts</code> (<code>uint</code>)</td>
      <td>Configures external trigger count/state via <code>tcd1304device.setup_triggers(ncounts)</code>.</td>
    </tr>
    <tr>
      <td><code>setup clock &lt;period&gt; [n]</code></td>
      <td><code>period</code> (float, sec), optional <code>n</code> (<code>uint</code>)</td>
      <td>Configures the software <code>IntervalTimer</code> clock via <code>clock_setup(secs, ntemp)</code>.</td>
    </tr>
    <tr>
      <td><code>start clock</code> / <code>stop clock</code></td>
      <td>None</td>
      <td>Sends header and starts <code>clock_start()</code>, or calls <code>clock_stop()</code>.</td>
    </tr>
    <tr>
      <td><code>setup submodule &lt;name&gt; [args/actions...]</code> / <code>setup tcd1304 submodule ...</code></td>
      <td><code>name</code>: <code>sh|clk|icg|cnvst|timer</code>; <code>prescale &lt;0..7&gt;</code>, <code>period &lt;u32&gt;</code>, <code>onA|offA|onB|offB &lt;u16&gt;</code>, <code>[no]invertA|B</code>, <code>master|slave|sync|ctrl2 &lt;u16&gt;</code>, <code>print|list</code>, <code>check</code>, <code>load</code>, <code>cldok|ldok|stop|run &lt;mask&gt;</code>, <code>force &lt;0..3&gt;</code></td>
      <td>Edits, checks, loads, or runs individual <code>SubModule</code> struct fields and registers via <code>strSubModule()</code>.</td>
    </tr>
    <tr>
      <td><code>close</code></td>
      <td>None</td>
      <td>Releases FlexPWM pins back to digital I/O via <code>tcd1304device.close()</code>.</td>	
    </tr>
  </tbody>
</table>

<h2>3. Low-Level FlexPWM Commands (<code>flexpwm ...</code>)</h2>
<table>
  <thead>
    <tr>
      <th>Command Syntax</th>
      <th>Target</th>
      <th>Behavior / Effect</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td><code>flexpwm dump</code></td>
      <td>All FlexPWM</td>
      <td>Prints header and calls <code>tcd1304device.register_dump()</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm stop</code></td>
      <td>All FlexPWM</td>
      <td>Calls <code>tcd1304device.stop_all()</code>. <em>(Note: top-level <code>stop</code> in <code>loop()</code> matches first if the input line starts with <code>stop</code>.)</em></td>
    </tr>
    <tr>
      <td><code>flexpwm close</code></td>
      <td>All FlexPWM</td>
      <td>Calls <code>tcd1304device.close()</code>, releasing pins back to digital I/O.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod|mask&gt; clear load ok</code></td>
      <td>Submodule (<code>0</code>&ndash;<code>3</code>) or hex mask (<code>0x1</code>&ndash;<code>0xF</code>)</td>
      <td>Clears <code>LDOK</code> via <code>clear_ldok(mask)</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod|mask&gt; set load ok</code></td>
      <td>Submodule (<code>0</code>&ndash;<code>3</code>) or hex mask (<code>0x1</code>&ndash;<code>0xF</code>)</td>
      <td>Sets <code>LDOK</code> via <code>set_ldok(mask)</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod|mask&gt; clear run</code></td>
      <td>Submodule (<code>0</code>&ndash;<code>3</code>) or hex mask (<code>0x1</code>&ndash;<code>0xF</code>)</td>
      <td>Stops counter(s) via <code>clear_run(mask)</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod|mask&gt; set run</code></td>
      <td>Submodule (<code>0</code>&ndash;<code>3</code>) or hex mask (<code>0x1</code>&ndash;<code>0xF</code>)</td>
      <td>Starts counter(s) via <code>set_run(mask)</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod&gt; set clock master</code></td>
      <td>Single submodule (<code>0</code>&ndash;<code>3</code>)</td>
      <td>Sets clock source to independent master via <code>set_clock_master(submod)</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod&gt; set clock slave</code></td>
      <td>Single submodule (<code>0</code>&ndash;<code>3</code>)</td>
      <td>Syncs and starts with submodule 0 via <code>set_clock_slave(submod)</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod&gt; set clock sync</code></td>
      <td>Single submodule (<code>0</code>&ndash;<code>3</code>)</td>
      <td>Syncs with submodule 0 and starts independently via <code>set_clock_sync(submod)</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod&gt; force</code></td>
      <td>Single submodule (<code>0</code>&ndash;<code>3</code>)</td>
      <td>Forces counter reload to <code>INIT</code> via <code>force(submod)</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod&gt; set init &lt;val&gt;</code></td>
      <td>Single submodule (<code>0</code>&ndash;<code>3</code>), <code>uint16</code></td>
      <td>Sets submodule <code>INIT</code> register via <code>set_init(submod, val)</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod&gt; set val0 &lt;val&gt;</code></td>
      <td>Single submodule (<code>0</code>&ndash;<code>3</code>), <code>uint16</code></td>
      <td>Sets comparator <code>VAL0</code> via <code>set_val0(submod, val)</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod&gt; set val1 &lt;val&gt;</code></td>
      <td>Single submodule (<code>0</code>&ndash;<code>3</code>), <code>uint16</code></td>
      <td>Sets comparator <code>VAL1</code> via <code>set_val1(submod, val)</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod&gt; set val2 &lt;val&gt;</code></td>
      <td>Single submodule (<code>0</code>&ndash;<code>3</code>), <code>uint16</code></td>
      <td>Sets comparator <code>VAL2</code> via <code>set_val2(submod, val)</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod&gt; set val3 &lt;val&gt;</code></td>
      <td>Single submodule (<code>0</code>&ndash;<code>3</code>), <code>uint16</code></td>
      <td>Sets comparator <code>VAL3</code> via <code>set_val3(submod, val)</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod&gt; set val4 &lt;val&gt;</code></td>
      <td>Single submodule (<code>0</code>&ndash;<code>3</code>), <code>uint16</code></td>
      <td>Sets comparator <code>VAL4</code> via <code>set_val4(submod, val)</code>.</td>
    </tr>
    <tr>
      <td><code>flexpwm &lt;submod&gt; set val5 &lt;val&gt;</code></td>
      <td>Single submodule (<code>0</code>&ndash;<code>3</code>), <code>uint16</code></td>
      <td>Sets comparator <code>VAL5</code> via <code>set_val5(submod, val)</code>.</td>
    </tr>
  </tbody>
</table>


<h2>4. EEPROM Metadata, Data Transfer, I/O, Diagnostics &amp; System Commands</h2>
<table>
  <thead>
    <tr>
      <th>Command Syntax</th>
      <th>Parameters / Options</th>
      <th>Behavior / Effect</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td><code>store coefficients &lt;a0&gt; &lt;a1&gt; &lt;a2&gt; &lt;a3&gt;</code> / <code>set coefficients ...</code></td>
      <td>4 floats (pixel-to-wavelength coefficients)</td>
      <td>Writes coefficients to EEPROM and prints current coefficients.</td>
    </tr>
    <tr>
      <td><code>coefficients</code> / <code>erase coefficients</code></td>
      <td>None</td>
      <td>Prints stored EEPROM coefficients or erases them.</td>
    </tr>
    <tr>
      <td><code>store identifier &lt;string&gt;</code> / <code>set identifier &lt;string&gt;</code></td>
      <td>Text string (up to 63 bytes)</td>
      <td>Writes device identifier to EEPROM and prints it.</td>
    </tr>
    <tr>
      <td><code>identifier</code> / <code>erase identifier</code></td>
      <td>None</td>
      <td>Prints stored EEPROM identifier or erases it.</td>
    </tr>
    <tr>
      <td><code>store units &lt;string&gt;</code> / <code>set units &lt;string&gt;</code></td>
      <td>Text string (up to 7 chars / 8-byte field)</td>
      <td>Writes units string (e.g., <code>nm</code>, <code>um</code>, <code>mm</code>) to EEPROM and prints it.</td>
    </tr>
    <tr>
      <td><code>units</code> / <code>erase units</code></td>
      <td>None</td>
      <td>Prints stored EEPROM units or erases them.</td>
    </tr>
    <tr>
      <td><code>store gain &lt;val&gt;</code> / <code>set gain &lt;val&gt;</code></td>
      <td><code>val</code> (float, <code>&gt; 0</code>)</td>
      <td>Validates gain, writes to EEPROM, updates <code>gain</code>/<code>vfs</code>/<code>vperbit</code>, and prints gain summary.</td>
    </tr>
    <tr>
      <td><code>gain</code> / <code>erase gain</code></td>
      <td>None</td>
      <td>Prints current gain/<code>vfs</code>/<code>vperbit</code>/<code>bits</code>, or erases EEPROM gain and resets to <code>TCD1304_DEFAULT_GAIN</code>.</td>
    </tr>
    <tr>
      <td><code>set ascii</code> / <code>set formatted</code> / <code>set binary</code> / <code>format</code></td>
      <td>None</td>
      <td>Sets or reports readout data format (<code>BINARY</code> or <code>ASCII</code>).</td>
    </tr>
    <tr>
      <td><code>set async</code> / <code>set synch</code></td>
      <td>None</td>
      <td>Toggles asynchronous vs. synchronous data transfer mode (<code>data_async</code>).</td>
    </tr>
    <tr>
      <td><code>enable crc</code> / <code>disable crc</code> / <code>enable sum</code> / <code>disable sum</code></td>
      <td>None</td>
      <td>Enables or disables automatic 8-bit CRC or 32-bit sum prefixing on data sends.</td>
    </tr>
    <tr>
      <td><code>send</code> / <code>send test</code> / <code>crc</code> / <code>send crc</code> / <code>sum</code> / <code>send sum</code></td>
      <td>None</td>
      <td>Sends current buffer, test ramp data, 8-bit CRC, or 32-bit sum over serial.</td>
    </tr>
    <tr>
      <td><code>adcs [navgs]</code> / <code>read analog inputs [navgs]</code></td>
      <td>Optional <code>navgs</code> (<code>uint</code>, default <code>1</code>)</td>
      <td>Reads and averages analog channels via <code>sendADCs()</code> and prints <code>ADCDATA</code>.</td>
    </tr>
    <tr>
      <td><code>set adcs &lt;navgs&gt;</code> / <code>set adcs off</code></td>
      <td><code>navgs</code> (<code>uint</code>) or <code>off</code></td>
      <td>Sets per-frame ADC averaging count or disables automatic ADC reporting.</td>
    </tr>
    <tr>
      <td><code>temperature</code> / <code>set temperature on|off</code></td>
      <td><code>on</code> or <code>off</code> (for <code>set temperature</code>)</td>
      <td>Reports MCU temperature via <code>tempmonGetTemp()</code> or enables/disables periodic temperature mode.</td>
    </tr>
    <tr>
      <td><code>read &lt;pin&gt;</code> / <code>set &lt;pin&gt; ...</code> / <code>pulse &lt;pin&gt; [usecs]</code> / <code>toggle &lt;pin&gt;</code></td>
      <td><code>&lt;pin&gt;</code>: <code>sync|busy|trigger|&lt;n&gt;</code>; <code>hi|lo|out|in|pullup|pulldown|nopull</code>; optional <code>usecs</code></td>
      <td>Reads digital pin state, sets pin mode/level, pulses pin, or toggles pin.</td>
    </tr>
    <tr>
      <td><code>toggle busy</code> / <code>clear busy</code> / <code>toggle sync</code> / <code>clear sync</code></td>
      <td>None</td>
      <td>Toggles or clears <code>busy</code> or <code>sync</code> pin state with device bookkeeping.</td>
    </tr>
    <tr>
      <td><code>set sync off|exposure|shutter|start|holdoff [usecs]</code> / <code>clear sync</code></td>
      <td>Optional <code>usecs</code> (<code>uint</code> for <code>holdoff</code>)</td>
      <td>Legacy/stubbed sync mode handlers (several print <code>not implemented yet</code>).</td>
    </tr>
    <tr>
      <td><code>attach ocpin</code> / <code>deattach ocpin</code> / <code>ocpin</code></td>
      <td>None (when <code>CONTROLLER_OCPIN</code> is defined)</td>
      <td>Attaches/detaches overcurrent change interrupt or reads current <code>CONTROLLER_OCPIN</code> state.</td>
    </tr>
    <tr>
      <td><code>version</code> / <code>configuration</code> / <code>pins</code> / <code>help [topic]</code></td>
      <td>Optional help topic key</td>
      <td>Prints firmware version/copyright, sensor/ADC constants, pin assignments, or CLI help text.</td>
    </tr>
    <tr>
      <td><code>set diagnostics</code> / <code>clear diagnostics</code></td>
      <td>None</td>
      <td>Enables or disables the <code>diagnostics</code> boolean flag.</td>
    </tr>
    <tr>
      <td><code>wait [...]</code></td>
      <td>Optional mode, <code>timeout</code>, <code>timestep</code>, flags</td>
      <td>Waits for <code>read</code>, <code>triggered read</code>, <code>trigger</code>, <code>pit</code>/<code>timer</code>, <code>pulse</code>, or <code>flexpwm</code> completion.</td>
    </tr>
    <tr>
      <td><code>stop</code> / <code>stop all</code> / <code>reboot</code></td>
      <td>None</td>
      <td>Calls <code>tcd1304device.stop_all()</code> or reboots the Teensy via <code>_reboot_Teensyduino_()</code>.</td>
    </tr>
  </tbody>
</table>

