#!/usr/bin/python

import os

import glob

import operator

import copy

import numpy as np

from scipy.signal import savgol_filter as savgol
from scipy.signal import find_peaks

from scipy.signal import argrelextrema
from scipy.interpolate import interp1d
from scipy.interpolate import make_interp_spline, BSpline

from scipy.ndimage import generic_filter, median_filter

from scipy.stats import median_abs_deviation as mad

from scipy.optimize import curve_fit, least_squares, minimize

from collections import Counter

import matplotlib as mpl
import matplotlib.pyplot as plt

from matplotlib.ticker import FormatStrFormatter
from matplotlib.colors import LinearSegmentedColormap
from matplotlib import cm, colors
from matplotlib.patches import Rectangle
from matplotlib.patches import Circle

from matplotlib.animation import FFMpegWriter

from datetime import datetime

from pathlib import Path

import itertools
from itertools import zip_longest

import pickle


try:
    import Thermistor
    has_Thermistor = True
except ModuleNotFoundError:
    has_Thermistor = False


def stringisint( s):
    try:
        val = int(s)
        return True
    except:
        return False

def stringisfloat( s):
    try:
        val = float(s)
        return True
    except:
        return False

def stringisstring( s):

    if stringisfloat(s):
        return False

    if stringisint(s):
        return False

    return True

def makeiterable(o):
    if hasattr(o,'__iter__'):
        return o
    return [0]

def picklesave(obj, filespec):
    with open(filespec, 'wb') as outfile:
        pickle.dump(obj, outfile, protocol=pickle.HIGHEST_PROTOCOL)
    return True
    
def pickleload(filespec):
    with open(filespec, 'rb') as outfile:
        obj = pickle.load(outfile)
    return obj

# ================================    

# for third y axis
def make_patch_spines_invisible(ax):
    ax.set_frame_on(True)
    ax.patch.set_visible(False)
    for sp in ax.spines.values():
        sp.set_visible(False)

# ==========================================================
# cleanup spectrum, cosmic ray, errant pixels, etc

def spectrum_median_filter( data, fp=13, passes = 2):
    #print( "spectrum_median_filter, fp", fp, "passes", passes )
    for n in range(passes):
        data = median_filter(data,footprint=fp)
        '''
        ydata = copy.deepcopy(data)
        data = median_filter(ydata,footprint=fp)
        '''
    return data

# ===================================================================================================================

def gaussian(x, amplitude, mean, sigma):
    return amplitude * np.exp(-(1./2)*((x - mean) / sigma)**2)

def fit_gaussian(x,data):
    popt, pcov = curve_fit(gaussian, x, data)
    perr = np.sqrt(np.diag(pcov))
    amplitude,mean,perr

def linef(x,y0,slope):
    return y0 + slope*x

def fit_linear(x,data):
    popt, pcov = curve_fit(linef, x, data)
    perr = np.sqrt(np.diag(pcov))
    y0,slope = popt
    return y0, slope, perr

def linear_xy(start,stop,npoints,a0,a1):
    x=np.linspace(start,stop,npoints)
    y=a0 + a1 *x
    return x, y
    

def fit_linear_list(x,ys,ylims,modellims,nmodel):
    a0 = []
    a1 = []
    lerr = []
    xmodel = np.linspace(modellims[0],modellims[1],nmodel)
    ymodel = []
    for y in ys:
        idx = np.where((y>0.3)&(y<1.0))
        a0_,a1_,lerr_ = fit_linear(x[idx],y[idx])
        a0.append(a0_)
        a1.append(a1_)
        lerr.append(lerr_)
        y_ = a0_ + a1_ * xmodel
        ymodel.append(y_)
    return a0,a1,lerr,xmodel,ymodel

def spline_smooth(x,y,xnew=None,k=3):
    if xnew is None:
        xnew = x
    spl = make_interp_spline(x, y, k=k)
    return spl(xnew)
    
# ===================================================================================================================
def remove_short_datasets(datasets):
    maxN = 0
    for d in datasets:
        N = len(d.frames)
        maxN = max(N,maxN)

    out = []
    for d in datasets:
        if len(d.frames) == maxN:
            out.append(d)
        else:
            exposure =None
            if 'exposure' in d.__dict__:
                exposure = d.exposure
            print("short dataset removed", exposure)
            
    return out

# ===================================================================================================================
def extract_adcdata(datasets,skipfirstframes=10):

    Vs = []
    for d in datasets:
        if 'adcdata' in d.__dict__:
            Vs.append(d.adcdata)
        elif 'adcdata' in d.frames[0].__dict__:
            Vs.append(d.frames[0].adcdata)

    if len(Vs):
        Vs = np.array(Vs)
        
    return Vs

def extract_temperatures(datasets, column=0, skipfirstframes=10):

    try:
        th = Thermistor.Thermistor()
    except Exception as e:
        print(e)
        return None
    
    Ts = []
    for d in datasets:
        try:
            V = d.frames[0].adcdata[0]
        except Exception as e:
            print("extract temperatures missing adcdata", e)
            return None

        #print('exposure',d.exposure,'voltage',V)

        try:
            T = th.temperatureC(V)
            #print('temperature',T)
        except Exception as e:
            print(e)
            return None

        Ts.append(T)
        
    return np.array(Ts)

# ===================================================================================================================
# for histogramming
def extract_baseline_flattened_ADU(datasets, skipfirstframes=10):
    baseline=np.array([d.data[skipfirstframes:,0,4:16].flatten() for d in datasets])
    return baseline.flatten()

def extract_baseline_flattened_Volts(datasets, skipfirstframes=10):
    baseline=np.array([d.vperbit*d.data[skipfirstframes:,0,4:16].flatten() for d in datasets])
    return baseline.flatten()
    
# ===================================================================================================================
# For baseline corrections
def extract_baseline_ADU( datasets, skipfirstframes=10):
    baseline=np.array([d.data[skipfirstframes:,0,4:16].flatten() for d in datasets])
    return np.median(baseline.flatten())

def extract_baseline_Volts( datasets, skipfirstframes=10):
    baseline=np.array([d.vperbit*d.data[skipfirstframes:,0,4:16].flatten() for d in datasets])
    return np.median(baseline.flatten())

# ===================================================================================================================
def extract_exposures( datasets):
    exposures = np.array([d.exposure for d in datasets])
    return exposures

# ===================================================================================================================
def extract_average_frames_ADU(datasets, skipfirstframes=10):
    data=np.array([np.average(d.data[skipfirstframes:,0],axis=0) for d in datasets])
    if len(datasets) == 1:
        data = data[0]
    return data

def extract_average_frames_Volts(datasets, skipfirstframes=10):
    data=np.array([d.vperbit*np.average(d.data[skipfirstframes:,0],axis=0) for d in datasets])
    if len(datasets) == 1:
        data = data[0]
    return data

# ===================================================================================================================
def extract_average_normalized_frames_ADU(datasets, skipfirstframes=10):
    datalist = []
    for d in datasets:
        baseline = np.median(d.data[10:,0,4:16].flatten())
        data = d.data - baseline
        data = np.array([a/t for a,t in zip(data[10:,0,:],d.frame_exposures[10:])])
        data = np.average(normdata,axis=0)
        datalist.append(data)
    return np.array(datalist)

def extract_average_normalized_frames_Volts(datasets, skipfirstframes=10):
    datalist = []
    for d in datasets:
        baseline = np.median(d.data[10:,0,4:16].flatten())
        data = d.vperbit*(d.data - baseline)
        print( "frame exposures", d.frame_exposures[10:] )
        data = np.array([a/t for a,t in zip(data[10:,0,:],d.frame_exposures[10:])])
        data = np.average(data,axis=0)
        datalist.append(data)
    return np.array(datalist)

# --------------------------------------------------------------
# single pixel or group of pixels

def extract_average_by_idx_ADU(datasets, idx, skipfirstframes=10):
    return extract_average_frames_ADU(dataset)[:,idx]

def extract_average_by_idx_Volts(datasets, idx, skipfirstframes=10):
    return extract_average_frames_Volts(dataset)[:,idx]

# --------------------------------------------------------------
# find the pixel number for the peak at specified wavelength, width is the expected line width (FWHM)
def extract_peak_pixel(datasets,wavelength,width,skipfirstframes=10,vmax=None,vmin=None):

    coeffs = dataset[0].coefficients
    nwidth = int(0.5+width/coeffs[1])
    nwindow = max(nwidth,8)

    x = datasets[0].xdata
    idx = np.where(np.abs(x-wavelength)<=width)
    idxoffset = idx[0][0]
    print("idx range", idx[0][0], idx[0][-1])

    # use data not saturating or in the noise
    if vmax is None:
        vmax = 0.66 * dataset[0].vfs

    if vmin is None:
        vmin = 0.1 * dataset[0].vfs

    print("vrange", vmin, vmax)

    idx0list = []
    for d in datasets:
        y = np.average(d.vperbit*d.data[skipfirstframes:,0],axis=0)

        ymax = np.max(y)
        if ymax <= vmax and ymax >= vmin:
            d2y = savgol(y,nwindow,3,deriv=2)
            
            # find the peak within the specified window
            idx0 = int(np.argmin(d2y[idx]))
            if idx0 > 0 and idx0 < len(idx[0]):
                idx0list.append(idx0)

    if len(idx0list) < 1:
        idx0 = None

    elif len(idx0list) == 1:
        idx0 = idx0list[0]+idx[0][0]

    else:
        idx0 = np.median(idx0list)+idx[0][0]
        print("median idx0", idx0)
        
        idx0 = int(idx0+0.5)

    return idx0

# --------------------------------------------------------------
# pixel by pixel variances at each dataset (or exposure)

def extract_pixel_variances_ADU(datasets, skipfirstframes=10):
    variances=np.array([np.var((d.data[skipfirstframes:-1,0]-d.data[skipfirstframes+1:,0]),axis=0)/2.0 for d in datasets])
    if len(datasets) == 1:
        variances = variances[0]
    return variances

def extract_pixel_variances_Volts(datasets, skipfirstframes=10):
    variances=np.array([np.var(d.vperbit*(d.data[skipfirstframes:-1,0]-d.data[skipfirstframes+1:,0]),axis=0)/2.0 for d in datasets])
    if len(datasets) == 1:
        variances = variances[0]
    return variances

def extract_pixel_variances_Volts_MAD(datasets, skipfirstframes=10):
    variances = np.array([(d.vperbit ** 2) * (mad(d.data[skipfirstframes:-1, 0] - d.data[skipfirstframes+1:, 0], axis=0, scale='normal') ** 2) / 2.0  for d in datasets])
    if len(datasets) == 1:
        variances = variances[0]
    return variances

# ===============================================================
class Peak:
    def __init__(
        self,
        center,
        sigma,
        amplitude,
        area=None,
        baseline=0.0,
        i0=None,
        i1=None,
        i2=None,
        raw_peak=None,
        fitted=False,
        approx=None,
        fit_info=None,
    ):
        self.center = float(center)
        self.sigma = float(sigma)
        self.amplitude = float(amplitude)
        self.area = (
            float(area)
            if area is not None
            else float(self.amplitude * np.sqrt(2.0 * np.pi) * self.sigma)
        )
        self.baseline = float(baseline)
        self.i0 = int(i0) if i0 is not None else None
        self.i1 = int(i1) if i1 is not None else None
        self.i2 = int(i2) if i2 is not None else None
        self.raw_peak = float(raw_peak) if raw_peak is not None else None
        self.fitted = bool(fitted)
        self.approx = approx
        self.fit_info = fit_info

    @property
    def fwhm(self):
        return 2.0 * np.sqrt(2.0 * np.log(2.0)) * self.sigma

    def eval(self, x):
        x_arr = np.asarray(x, dtype=float)
        return self.baseline + gaussian(x_arr, self.amplitude, self.center, self.sigma)

    def __repr__(self):
        tag = "fit" if self.fitted else "d2"
        return (
            f"Peak({tag}: x0={self.center:.3f}, A={self.amplitude:.4g}, "
            f"sig={self.sigma:.4g}, area={self.area:.4g})"
        )


def fit_gaussian_window(x, y, x0_seed, sigma_seed, x_left=None, x_right=None, edge_frac=1.0):
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)

    lo = -np.inf if x_left is None else (x0_seed - edge_frac * abs(x0_seed - x_left))
    hi = np.inf if x_right is None else (x0_seed + edge_frac * abs(x_right - x0_seed))

    if not np.isfinite(lo):
        lo = x0_seed - 3.0 * abs(sigma_seed)
    if not np.isfinite(hi):
        hi = x0_seed + 3.0 * abs(sigma_seed)

    mask = (x >= min(lo, hi)) & (x <= max(lo, hi))
    if np.count_nonzero(mask) < 4:
        return None

    xw = x[mask]
    yw = y[mask]

    b0 = float(np.min(yw))
    y_sub = yw - b0

    dx_med = float(np.median(np.abs(np.diff(xw)))) if len(xw) > 1 else 1.0
    amp_init = max(float(np.max(y_sub)), 1e-9)
    sig_init = max(abs(float(sigma_seed)), dx_med)
    span = max(float(xw.max() - xw.min()), dx_med)

    p0 = [amp_init, float(x0_seed), sig_init]
    bounds = (
        [0.0, float(xw.min()), 1e-3 * dx_med],
        [np.inf, float(xw.max()), max(5.0 * span, 1.0)],
    )

    try:
        popt, pcov = curve_fit(gaussian, xw, y_sub, p0=p0, bounds=bounds, maxfev=2000)
    except Exception:
        return None

    amp_fit, x0_fit, sig_fit = popt
    area_fit = amp_fit * np.sqrt(2.0 * np.pi) * sig_fit
    perr = (
        np.sqrt(np.diag(pcov))
        if pcov is not None and np.all(np.isfinite(pcov))
        else np.full(3, np.nan)
    )

    return {
        "center": float(x0_fit),
        "sigma": float(sig_fit),
        "amplitude": float(amp_fit),
        "area": float(area_fit),
        "baseline": b0,
        "perr": perr.tolist(),
        "n_pts": int(len(xw)),
    }


def find_approximate_peaks(x, y, nwindow=19, npoly=3, snr_thresh=5.0):

    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)

    def interpzero(x_arr, y_arr, i1, i2):
        x1, x2 = x_arr[i1], x_arr[i2]
        y1, y2 = y_arr[i1], y_arr[i2]
        dy = y1 - y2
        if dy:
            return x1 - y1 * (x1 - x2) / dy
        return 0.5 * (x1 + x2)

    d2y = savgol(y, nwindow, npoly, deriv=2)
    med = np.median(d2y)
    mad = np.median(np.abs(d2y - med))
    noise_std = 1.4826 * mad if mad > 0 else np.std(d2y)
    indices, _ = find_peaks(-d2y, height=-med + snr_thresh * noise_std, prominence=2.0 * noise_std)

    peaks = []
    n = len(x)

    for i0 in indices:
        if i0 == 0 or i0 >= n - 1:
            continue

        dx = abs(x[i0 + 1] - x[i0 - 1]) / 2.0
        if dx == 0.0:
            continue

        curvature = -d2y[i0] / (dx * dx)

        i1 = i0
        while i1 > 0 and d2y[i1] < 0.0:
            i1 -= 1
        if i1 == 0:
            continue
        x1 = interpzero(x, d2y, i1, i1 + 1)

        i2 = i0
        while i2 < n - 1 and d2y[i2] < 0.0:
            i2 += 1
        if i2 >= n - 1:
            continue
        x2 = interpzero(x, d2y, i2 - 1, i2)

        sigma = abs(x2 - x1) / 2.0
        if sigma <= 0.0:
            continue

        amplitude = curvature * (sigma * sigma)
        area = amplitude * np.sqrt(2.0 * np.pi) * sigma

        peaks.append(
            Peak(
                center=x[i0],
                sigma=sigma,
                amplitude=amplitude,
                area=area,
                i0=int(i0),
                i1=int(i1),
                i2=int(i2),
                raw_peak = np.nanmax(y[i1:max(i2, i1 + 1)]),
                fitted=False,
            )
        )

    return peaks


def find_spectral_peaks(x, y, nwindow=19, npoly=3, snr_thresh=5.0, edge_frac=1.0):
    x = np.asarray(x, dtype=float)
    approx_peaks = find_approximate_peaks(x, y, nwindow=nwindow, npoly=npoly, snr_thresh=snr_thresh)

    fitpeaks = []
    for p in approx_peaks:
        try:
            pfit = fit_gaussian_window(
                x,
                y,
                x0_seed=p.center,
                sigma_seed=p.sigma,
                x_left=x[p.i1],
                x_right=x[p.i2],
                edge_frac=edge_frac,
            )

            if pfit is not None:

                if len(fitpeaks) and abs(pfit["center"]-fitpeaks[-1].center)<0.1:
                    continue
                
                fitpeaks.append(
                    Peak(
                        center=pfit["center"],
                        sigma=pfit["sigma"],
                        amplitude=pfit["amplitude"],
                        area=pfit["area"],
                        baseline=pfit["baseline"],
                        i0=p.i0,
                        i1=p.i1,
                        i2=p.i2,
                        raw_peak = p.raw_peak,
                        fitted=True,
                        approx=p,
                        fit_info=pfit,
                    )
                )
            else:
                fitpeaks.append(p)
        except Exception as e:
            print(e)
            fitpeaks.append(p)

    return fitpeaks

def find_frequent_wavelengths(peaks_rows, tol_nm=0.5, min_count=3):
    centers = np.sort(np.array([p.center for row in peaks_rows for p in row], dtype=float))
    if centers.size == 0:
        return []

    clusters = [[float(centers[0])]]
    for c in centers[1:]:
        c = float(c)
        if c - clusters[-1][-1] < tol_nm:
            clusters[-1].append(c)
        else:
            clusters.append([c])

    return [float(np.median(cl)) for cl in clusters if len(cl) >= min_count]

def group_peaks_by_wavelength(peaks_rows, exposures, target_wavelengths=None, tol=1.0, decimals=2):
    exposures = np.asarray(exposures, dtype=float)
    n_exp = len(exposures)

    if target_wavelengths is None:
        target_wavelengths = find_frequent_wavelengths(peaks_rows,tol_nm=tol)

    # Keep the unrounded float for distance matching if desired, or use the rounded key consistently
    targets = []
    seen_keys = set()
    for wl in target_wavelengths:
        key = round(float(wl), decimals)
        if key not in seen_keys:
            seen_keys.add(key)
            targets.append((key, float(wl)))

    series = {
        key: {
            "wavelength": key,
            "i0":None,
            "exp_indices": list(range(n_exp)),
            "exposures": exposures.tolist(),
            "peaks": [None] * n_exp,
            "raw_amplitudes": np.full(n_exp, np.nan, dtype=float),
            "amplitudes": np.full(n_exp, np.nan, dtype=float),
            "areas": np.full(n_exp, np.nan, dtype=float),
        }
        for key, _ in targets
    }

    for exp_idx, row in enumerate(peaks_rows):
        used_keys = set()
        for p in row:
            best_key = None
            best_dist = tol
            for key, ref_wl in targets:
                if key in used_keys:
                    continue
                dist = abs(p.center - ref_wl)
                if dist <= best_dist:
                    best_dist = dist
                    best_key = key

            if best_key is not None:
                used_keys.add(best_key)
                rec = series[best_key]
                rec["peaks"][exp_idx] = p
                rec["raw_amplitudes"][exp_idx] = p.raw_peak
                rec["amplitudes"][exp_idx] = p.amplitude
                rec["areas"][exp_idx] = p.area

    return series


def peak_series_inl(peaks_series, metric, vfs, fitrange=(0.2,0.75)):
    out = {}
    for wl, rec in peaks_series.items():
        y = rec.get(metric)
        if y is None:
            continue
        print("line fit",wl,metric)
        out[wl] = scalar_inl(rec["exposures"], y, vfs, fitrange)
        #print(out[wl])
    return out

def nearest_wavelength_key(any_numerically_keyed_series_or_dict, target_wl, max_tol=None):
    if not any_numerically_keyed_series_or_dict:
        return None
    keys = list(any_numerically_keyed_series_or_dict.keys())
    best_key = min(keys, key=lambda k: abs(float(k) - float(target_wl)))
    if max_tol is not None and abs(float(best_key) - float(target_wl)) > float(max_tol):
        return None
    return best_key

# --------------------------------------------------------------
def extract_spectral_analysis_Volts(datasets, skipfirstframes=10, fitrange=(0.2,0.75), tol=0.75, \
                                    peakwavelengths=None, peakwidths=None):

    sortdataset(datasets,'exposure')

    # Voltage full scale
    try:
        vfs = list( set( [d.vfs for d in datasets]) )
        
        if len(vfs) > 1:
            raise ValueError("nmultiple vfs values in datsets")

        elif len(vfs) == 1:
            vfs = vfs[0]

        else:
            vfs = 1.0
    except Exception as e:
        print( 'vfs, error', e )
        vfs = 1.0

    # useful pixels - omitting the dummy and masked pixels
    i0 = datasets[0].darkstop+3
    i1 = datasets[0].datastop

    # the exposures as a numpy array
    exposures = extract_exposures(datasets)

    xpixels      = datasets[0].xpixels
    xwavelengths = datasets[0].xdata

    # Averaged spectra
    averaged_spectra = extract_average_frames_Volts(datasets,skipfirstframes)
    averaged_spectra = np.array([a-np.nanmedian(a[4:16]) for a in list(averaged_spectra)])

    normalized_averaged_spectra = [a/e for a,e in zip(list(averaged_spectra),list(exposures))]
    
    normalized_averaged_spectra_inbounds = []
    for a, b in zip(normalized_averaged_spectra, averaged_spectra):
        a_masked = np.array(a, dtype=float, copy=True)
        a_masked[b > 1.25] = np.nan
        normalized_averaged_spectra_inbounds.append(a_masked)
    
    averaged_spectra_legend = ['%.3g'%(e_) for e_ in exposures]

    # automatic peak finding

    nwindow = 21
    if datasets[0].coefficients[1]:
        nwindow = int(peakwidths/datasets[0].coefficients[1])
        nwindow = int((nwindow/2)*2+1)
        print(nwindow)

    peaks_rows = []
    for s in list(averaged_spectra):
        peaks=find_spectral_peaks(xwavelengths,s,nwindow=nwindow)
        peaks=sorted(peaks, key=operator.attrgetter('amplitude'), reverse=True)[:6]
        peaks_rows.append(peaks)
        '''
        print("")
        print(*peaks, sep='\n')
        '''
        
    wl_seeds = find_frequent_wavelengths(peaks_rows, tol_nm=tol, min_count=3)
    print("wl_seeds", wl_seeds)

    peaks_series = group_peaks_by_wavelength(peaks_rows, exposures, target_wavelengths=wl_seeds, tol=tol)
    print("peaks_series keys", ' '.join([str(p) for p in peaks_series]))

    for wl, rec in peaks_series.items():
        raw_amplitudes = np.asarray(rec['raw_amplitudes'], dtype=float)

        w1 = np.where(raw_amplitudes > fitrange[0])[0]
        if len(w1) < 5:
            continue
        idx1 = int(w1[0])

        w2 = np.where(raw_amplitudes > fitrange[1])[0]
        idx2 = len(raw_amplitudes) if len(w2) < 1 else int(w2[0])

        if idx2 - idx1 < 5:
            continue

        sub_peaks = rec['peaks'][idx1:idx2]
        pix_indices = [pk.i0 for pk in sub_peaks if pk is not None and pk.i0 is not None]
        if not pix_indices:
            continue

        i0 = Counter(pix_indices).most_common(1)[0][0]
        rec['i0'] = i0
        rec['raw_amplitudes'] = np.array([s[i0] for s in averaged_spectra], dtype=float)
        
    
    raw_amplitudes_inl = peak_series_inl(peaks_series,'raw_amplitudes',vfs,fitrange)
    amplitudes_inl = peak_series_inl(peaks_series,'amplitudes',vfs,fitrange)
    areas_inl = peak_series_inl(peaks_series,'areas',vfs,fitrange)
    
    '''
    for p in peaks_series:
        print("")
        print("peak_series",p)
    '''
        
    # Find the maximum at each exposure
    averaged_maxima = np.max(averaged_spectra[:,i0:i1],axis=1)
    overall_maximum = np.max(averaged_maxima)
                    
    return dict(
        vfs=vfs,
        wavelengths=xwavelengths,
        exposures=exposures,
        averaged_spectra=averaged_spectra,
        averaged_spectra_legend=averaged_spectra_legend,
        averaged_maxima=averaged_maxima,
        overall_maximum=overall_maximum,
        normalized_averaged_spectra=normalized_averaged_spectra,
        peaks_rows=peaks_rows,
        peaks_series=peaks_series,
        peaks_legend = [str(k) for k in peaks_series.keys()],
        raw_amplitudes_inl = raw_amplitudes_inl,
        amplitudes_inl = amplitudes_inl,
        areas_inl = areas_inl,
        normalized_averaged_spectra_inbounds = normalized_averaged_spectra_inbounds
        )

# =======================================================================
def pixel_slope_intercept(x, y, flyer=4.5):
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)

    # Pass 1: initial OLS along axis=0 (exposures)
    x_m = np.mean(x, axis=0)
    y_m = np.mean(y, axis=0)
    denom = np.sum((x - x_m) ** 2, axis=0)
    a1 = np.where(denom > 0, np.sum((x - x_m) * (y - y_m), axis=0) / denom, np.nan)
    a0 = y_m - a1 * x_m

    yerr = y - (a0 + a1 * x)
    med = np.median(yerr, axis=0, keepdims=True)
    sigma_res = 1.4826 * np.median(np.abs(yerr - med), axis=0, keepdims=True)

    # Mask fliers (guard against zero MAD on noiseless synthetic tests)
    valid = np.where(sigma_res > 0, np.abs(yerr - med) <= flyer * sigma_res, yerr == med)

    if np.any(~valid):
        # Pass 2: refit on valid points per pixel
        n_valid = np.sum(valid, axis=0)
        x_masked = np.where(valid, x, np.nan)
        y_masked = np.where(valid, y, np.nan)

        x_m2 = np.nanmean(x_masked, axis=0)
        y_m2 = np.nanmean(y_masked, axis=0)
        dx = x_masked - x_m2
        dy = y_masked - y_m2
        denom2 = np.nansum(dx ** 2, axis=0)

        a1 = np.where((n_valid >= 2) & (denom2 > 0), np.nansum(dx * dy, axis=0) / denom2, a1)
        a0 = y_m2 - a1 * x_m2

    return a0, a1, valid

def pixel_gains_noise(means,variances, a1_for_noise=None):

    a0,a1,valid = pixel_slope_intercept(means,variances,flyer=4.5)
    
    # gain as e-/mv
    gains = 1.0/(a1*1000.0)

    # noise in e-
    if a1_for_noise is None:
        a1_for_noise = a1
    
    noises = np.sqrt(np.maximum(0.0,a0))*(1.0/a1_for_noise)

    return dict(gains=gains, noises=noises, a0=a0, a1=a1)


# --------------------------------------------------------------
def scalar_slope_intercept(x, y, flyer=4.5):

    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)

    # Pass 1: initial 1D OLS
    x_m = np.mean(x)
    y_m = np.mean(y)
    dx = x - x_m
    dy = y - y_m
    denom = np.sum(dx ** 2)

    if denom <= 0 or len(x) < 2:
        return np.nan, np.nan, np.ones_like(x, dtype=bool)

    a1 = np.sum(dx * dy) / denom
    a0 = y_m - a1 * x_m

    yerr = y - (a0 + a1 * x)
    med = np.median(yerr)
    sigma_res = 1.4826 * np.median(np.abs(yerr - med))

    # Mask fliers (guard against zero MAD on noiseless synthetic tests)
    valid = (np.abs(yerr - med) <= flyer * sigma_res) if sigma_res > 0 else (yerr == med)

    if np.any(~valid):
        # Pass 2: refit on valid points only
        x_v = x[valid]
        y_v = y[valid]
        if len(x_v) >= 2:
            x_m2 = np.mean(x_v)
            y_m2 = np.mean(y_v)
            dx2 = x_v - x_m2
            dy2 = y_v - y_m2
            denom2 = np.sum(dx2 ** 2)
            if denom2 > 0:
                a1 = np.sum(dx2 * dy2) / denom2
                a0 = y_m2 - a1 * x_m2

    return a0, a1, valid


def scalar_inl(x, y, vfs, fitrange, minpoints=3):

    x = np.asarray(x, dtype=float)    
    y = np.asarray(y, dtype=float)    

    ymin,ymax = fitrange
    #idx = np.where((y>ymin)&(y<ymax))[0]

    # older gain 8 datasets, range is 1
    if vfs <= 0.85 and ymax >= 0.5:
        ymax = 0.5
    
    idx1 = np.where(y>ymin)[0]
    if len(idx1) < minpoints:
        print("scalar inl dropping, too few above min", len(idx1))
        return None
    idx1 = idx1[0]
    
    idx2 = np.where(y>ymax)[0]
    if len(idx2) < 1:
        idx2 = len(y)
    else:
        idx2 = idx2[0]

    if idx2-idx1<minpoints:
        print("scalar inl dropping, too few in fitrange", idx2-idx1)
        return None
    
    a0, a1, valid = scalar_slope_intercept(x[idx1:idx2],y[idx1:idx2])
    
    yfit = a0 + a1 *x

    inl = (y - yfit)/vfs

    return dict(a0=a0,a1=a1,x=x,yfit=yfit,inl=inl)

    
def scalar_gain_noise(means, variances, a1_for_noise=None):
    
    a0, a1, valid = scalar_slope_intercept(means, variances)

    # gain as e-/mV (guard against non-positive or NaN slope)
    gain = 1.0 / (a1 * 1000.0) if np.isfinite(a1) and a1 > 0 else np.nan
        
    # readout noise in e-
    if a1_for_noise is None:
        a1_for_noise = a1
    
    noise = (
        np.sqrt(np.maximum(0.0, a0)) / a1_for_noise
        if np.isfinite(a0) and np.isfinite(a1_for_noise) and a1_for_noise > 0
        else np.nan
    )

    return dict(gain=gain, noise=noise, a0=a0, a1=a1)


def extract_pixel_PTC_analysis_Volts(datasets, skipfirstframes=10, \
                                     floor_range=[0.,0.002], \
                                     transition_range=[0.01,0.04], \
                                     linear_range=None):

    print("extract_pixel_PTC_analysis_Volts datasets", len(datasets))
    
    # =================================
    # we drop the incomplete datasets
    datasets = remove_short_datasets(datasets)
    
    # =============================        
    vfs = list( set( [d.vfs for d in datasets]) )
    if len(vfs) > 1:
        raise ValueError("multiple vfs values in datsets")
    vfs = vfs[0]

    if linear_range is None:
        if vfs < 1:
            linear_range=(0.22,0.45)
        elif vfs < 2.1:
            linear_range=(0.25,0.65)
        else:
            linear_range=(0.25,0.75)
            
    vperbit = list( set( [d.vperbit for d in datasets]) )
    if len(vperbit) > 1:
        raise ValueError("multiple vperbit values in datsets")

    vperbit = vperbit[0]
    
    # =============================
    # basic house keeping, sort by exposure
    
    sortdataset(datasets,'exposure')

    exposures = extract_exposures(datasets)
    print("exposures", exposures)

    xpixels   = datasets[0].xpixels

    # --------------------------------------
    temperatures = None
    try:
        temperatures = extract_temperatures(datasets)
    except Exception as e:
        print("PTC temperatures extraction", e)
        
    # =================================================================
    # Means and variances, after the first frames
    
    baseline  = extract_baseline_Volts(datasets,skipfirstframes)    
    means     = extract_average_frames_Volts(datasets,skipfirstframes)
    means     = means-baseline    

    variances = extract_pixel_variances_Volts(datasets,skipfirstframes)

    # ----------------------------------------------------------------
    # Means and variances for pixels after the leading blank pixels
    
    i0 = datasets[0].darkstop+3
    i1 = datasets[0].datastop
    xpixels   = xpixels[i0:i1]
    means     = means[:,i0:i1]
    variances = variances[:,i0:i1]

    # ----------------------------------------------------------------
    # Scalar central and global means and variances
    
    central_means = np.median(means[:,1500:-1500],axis=1)
    central_variances = np.median(variances[:,1500:-1500],axis=1)

    global_means = np.median(means[:],axis=1)
    global_variances = np.median(variances[:,],axis=1)

    # =================================================================
    # Graphics range
    valid_vars = variances[np.isfinite(variances)]
    if len(valid_vars) > 0:
        variance_graph_max = max(2.45e-5, 1.5 * np.percentile(valid_vars, 98))
    else:
        variance_graph_max = 2.45e-5
    
    means_graph_max = 1.2
    means_max = np.max(means)
    if means_max < .66 * means_graph_max:
        means_graph_max = 1.1 * means_max

    # ================================================================
    framewise_means = np.median(means,axis=1)

    minfit, maxfit = linear_range
        
    idxfit_linear= np.where((framewise_means>minfit)&(framewise_means<maxfit))[0]

    minfit, maxfit = transition_range
    idxfit_transition = np.where((framewise_means>minfit)&(framewise_means<maxfit))[0]

    minfit, maxfit = floor_range
    idxfit_floor = np.where((framewise_means>minfit)&(framewise_means<maxfit))[0]

    # -----------------------------------------------------------------
    # Per pixel slope and intercept
    pixel_linear_region_ptc = None
    pixel_transition_region_ptc = None
    pixel_floor_region_ptc = None

    pixel_gain = None
    pixel_noise = None
    pixel_a0 = None
    pixel_a1 = None
    
    a1 = None

    idxfit = idxfit_linear
    if len(idxfit) > 5:
        try:
            pixel_linear_region_ptc = pixel_gains_noise(means[idxfit,:],variances[idxfit,:])
            pixel_gain = pixel_linear_region_ptc['gains']
            pixel_a1 = pixel_linear_region_ptc['a1']
            pixel_a0 = pixel_linear_region_ptc['a0']
        except Exception as e:
            print("pixel gains fit", e)

    idxfit = idxfit_transition
    if len(idxfit) > 5:
        try:
            pixel_transition_region_ptc = pixel_gains_noise(means[idxfit,:],variances[idxfit,:], pixel_a1)
        except Exception as e:
            print("pixel transition gains fit", e)
            
    idxfit = idxfit_floor
    if len(idxfit) > 5:
        try:
            pixel_floor_region_ptc = pixel_gains_noise(means[idxfit,:],variances[idxfit,:], pixel_a1)
            pixel_noise = pixel_floor_region_ptc['noises']
        except Exception as e:
            print("pixel floor gains fit", e)
            

    pixel_ptc = dict(linear_region=pixel_linear_region_ptc,
                     transition_region=pixel_transition_region_ptc,
                     floor_region=pixel_floor_region_ptc,
                       gain=pixel_gain,
                       noise=pixel_noise,
                       a0=pixel_a0,
                       a1=pixel_a1)
    
    # -----------------------------------------------------------------
    # Central linearity, means versus exposures
    central_inl = None
    central_linear_region_ptc = None
    central_transition_region_ptc = None
    central_floor_region_ptc = None

    central_gain = None
    central_noise = None
    central_a0 = None
    central_a1 = None
    
    try:
        central_inl = scalar_inl(exposures,central_means,vfs,linear_range)
    except Exception as e:
        print("central INL fit", e)

    idxfit = idxfit_linear
    if len(idxfit) > 5:
        try:
            central_linear_region_ptc = scalar_gain_noise(central_means[idxfit],central_variances[idxfit])

            central_gain = central_linear_region_ptc['gain']
            central_a0 = central_linear_region_ptc['a0']
            central_a1 = central_linear_region_ptc['a1']
        except Exception as e:
            print("central gain region ptc", e)

    idxfit = idxfit_transition
    if len(idxfit) > 5:
        try:
            central_transition_region_ptc = scalar_gain_noise(central_means[idxfit],central_variances[idxfit], central_a1)
        except Exception as e:
            print("central transition region ptc", e)
            
    idxfit = idxfit_floor
    if len(idxfit) > 5:
        try:
            central_floor_region_ptc = scalar_gain_noise(central_means[idxfit],central_variances[idxfit], central_a1)
            central_noise = central_floor_region_ptc['noise']
        except Exception as e:
            print("central floor region ptc", e)
            
    central_ptc = dict(linear_region=central_linear_region_ptc,
                       transition_region=central_transition_region_ptc,
                       floor_region=central_floor_region_ptc,
                       gain=central_gain,
                       noise=central_noise,
                       a0=central_a0,
                       a1=central_a1)

    # -----------------------------------------------------------------
    # Global linearity, means versus exposures
    global_inl = None
    global_linear_region_ptc = None
    global_transition_region_ptc = None
    global_floor_region_ptc = None

    global_gain = None
    global_noise = None
    global_a0 = None
    global_a1 = None
    
    a1 = None
    
    try:
        global_inl = scalar_inl(exposures,global_means,vfs,linear_range)
    except Exception as e:
        print("global INL fit", e)

    idxfit = idxfit_linear
    if len(idxfit) > 5:
        try:
            global_linear_region_ptc = scalar_gain_noise(global_means[idxfit],global_variances[idxfit])
            global_gain = global_linear_region_ptc['gain']
            global_a0 = global_linear_region_ptc['a0']
            global_a1 = global_linear_region_ptc['a1']
        except Exception as e:
            print("global linear region ptc", e)

    idxfit = idxfit_transition
    if len(idxfit) > 5:
        try:
            global_transition_region_ptc = scalar_gain_noise(global_means[idxfit],global_variances[idxfit], global_a1)
        except Exception as e:
            print("global transition region ptc", e)
            
    idxfit = idxfit_floor
    if len(idxfit) > 5:
        try:
            global_floor_region_ptc = scalar_gain_noise(global_means[idxfit],global_variances[idxfit], global_a1)
            global_noise = global_floor_region_ptc['noise']
        except Exception as e:
            print("global floor region ptc", e)
            
    global_ptc = dict(linear_region=global_linear_region_ptc,
                      transition_region=global_transition_region_ptc,
                      floor_region=global_floor_region_ptc,
                      gain=global_gain,
                      noise=global_noise,
                      a0=global_a0,
                      a1=global_a1)

    return dict(vfs=vfs,
                exposures = exposures,
                xpixels = xpixels,
                means = means,
                variances = variances,
                pixel_ptc = pixel_ptc,
                central_means = central_means,
                central_variances = central_variances,
                central_inl = central_inl,
                central_ptc = central_ptc,
                global_means = global_means,
                global_variances = global_variances,
                global_inl = global_inl,
                global_ptc = global_ptc,
                temperatures = temperatures
                )


# --------------------------------------------------------------
# global means and variances for each dataset (or exposure)

def extract_global_means_ADU(datasets, skipfirstframes=10, trim=1000):
    # flatten for each dataset
    globalmeans=np.array([np.average(d.data[skipfirstframes:,0,trim:-trim]) for d in datasets])
    return globalmeans

def extract_global_means_Volts(datasets, skipfirstframes=10, trim=1000):
    # flatten for each dataset
    globalmeans=np.array([d.vperbit*np.average(d.data[skipfirstframes:,0,trim:-trim]) for d in datasets])
    return globalmeans

def extract_global_variances_ADU(datasets, skipfirstframes=10, trim=1000):
    # flatten for each dataset
    globalvars=np.array([np.var((d.data[skipfirstframes:-1,0,trim:-trim]-d.data[skipfirstframes+1:,0,trim:-trim]))/2.0 for d in datasets])
    return globalvars

def extract_global_variances_Volts(datasets, skipfirstframes=10, trim=1000):
    # flatten for each dataset
    globalvars=np.array([np.var(d.vperbit*(d.data[skipfirstframes:-1,0,trim:-trim]-d.data[skipfirstframes+1:,0,trim:-trim]))/2.0 for d in datasets])
    return globalvars


# ===================================================================================================================
class FLEXPWM:

    def __init__( self, name, period, onA, offA, invertA, onB, offB, invertB):

        self.name = name
        
        self.period  = period

        self.onA = onA
        self.offA = offA
        self.invertA = invertA

        self.onB = onB
        self.offB = offB
        self.invertB = invertB

    def dump( self ):

        s = 'FLEXPWM: ' + self.name 
        for key, val in self.__dict__.items():
            s += ' ' + key + '=' + str(val)
            
        print(s)

        return True

    def draw(self,ax,stop,yoffset):

        def draw_(ax,on,off,stop,invert,yoffset):

            x = 0

            step1 = on
            step2 = off-on
            step3 = period-off

            if invert:
                offstate = 1 + yoffset
                onstate = yoffset
            else:
                onstate = 1 + yoffset
                offstate = yoffset                
            
            while x < stop:
                if step1 > 0:
                    ax.axhline(offstate,x,x+step1)
                    x = x+step1
                if step2 > 0:
                    ax.axvline(x,offstate,onstate)
                    ax.axhline(onstate,x,x+step2)
                    x = x+step2
                    ax.axvline(x,offstate,onstate)
                if step3 > 0:
                    ax.axhline(onstate,x,x+step3)
                    x = x+step3

        draw_(ax,self.onA,self.offA,self.period,self.invertA,yoffset)

        draw_(ax,self.onB,self.offB,self.period,self.invertB,yoffset)
            
        
# ===================================================================================================================
class DATAFrame:

    def __init__( self, lines, parentinstance, offsetdigits = 5 ):

        self.parent = parentinstance
        self.weight = 1
        self.isimage = False
        
        # ----------------------------------------------------------------
        # Read the file, load data and exec lines with '='

        self.isint = False
        
        rows = None
        for line in lines:

            line = line.strip()
            if not len(line):
                continue

            if '=' in line:
                if line[0] == '#':
                    line = line[1:].strip()
                exec( line, self.__dict__ )
                
            elif line.startswith( "# END" ) or line.startswith( "# end" ):
                break
            
            elif line.startswith( "# DATA" ) or line.startswith( "# data" ):
                rows = []
                self.isimage = False
                self.isint = ('int64' in line) or ('int32') in line or ('uint16' in line)

            elif line.startswith( "# IMAGE" ) or line.startswith( "# image" ):
                rows = []
                self.isimage = True
                self.isint = 'uint16' in line

            elif rows is not None:
                if self.isint:
                    rows.append( [ int(r) for r in line.split() ] )
                else:
                    rows.append( [ float(r) for r in line.split() ] )

        # ----------------------------------------------------------------
        # These are all historical, retained for backwards compatibility
        
        if 'INTERVAL' in self.__dict__:
            self.__dict__['interval'] = round( float(self.INTERVAL)*1.E-6, offsetdigits )

        if 'SHUTTER' in self.__dict__:
            self.__dict__['shutter'] = round( float(self.SHUTTER)*1.E-6, offsetdigits )

        if 'CLOCK' in self.__dict__:
            self.__dict__['clock'] = round( float(self.CLOCK)*1.E-6, offsetdigits )
            
        if 'TRIGGERELAPSED' in self.__dict__:
            self.__dict__['offset'] = round( float(self.TRIGGERELAPSED)*1.E-6, offsetdigits )
            self.__dict__['elapsed'] = round( float(self.TRIGGERELAPSED)*1.E-6, offsetdigits )

        # added 25/2/11
        if 'ELAPSED' in self.__dict__:
            self.__dict__['offset'] = round( float(self.ELAPSED)*1.E-6, offsetdigits )
            self.__dict__['elapsed'] = round( float(self.ELAPSED)*1.E-6, offsetdigits )

        if 'nanotimestamp' in self.__dict__:
            self.__dict__['offset'] = round( float(self.nanotimestamp)*1.E-9, offsetdigits )


        if 'ACCUMULATE' in self.__dict__:
            try:
                self.weight = max( self.ACCUMULATE, 1 )
            except Exception as e:
                print( 'ACCUMULATE', e )

        # ======================================================================
        # historical, image data support, else  from rows to columns 
        if self.isimage:
            self.data = np.array(rows)

        else:
            self.data = np.array(rows).T

            for n,d in enumerate(self.data):
                self.__dict__['chan%d'%n] = self.data[n]

            if 'LABELS' in self.__dict__:
                for n,s in enumerate(self.LABELS):
                    self.__dict__[s] = self.data[n]

    # Data in volts, if read as integers convert to volts and apply baseline
    def dataVolts(self,col=0,dark_subtraction=True,offset_subtraction=False, vfs=None, offset=None):

        data = self.data[col]

        if self.isint:

            # --------------------------------------------
            if vfs is not None:
                bits = self.parent.bits
                data = data * vfs/(2.**bits)
                
                if offset is not None:
                    data = data - offset
            # --------------------------------------------
            else:

                if self.parent.vperbit:
                    data = data * self.parent.vperbit

                if offset_subtraction:

                    if 'offset' in self.__dict__:
                        print("offset subtraction", self.offset)
                        data = data - self.offset

                    elif 'scale_offset' in self.parent.__dict__:
                        print("parent scale_offset subtraction", self.parent.scale_offset)
                        data = data - self.parent.scale_offset

                    elif 'darkstart' in self.parent.__dict__ and self.parent.darkstart > 0:
                        offset = np.median(data[::darkstart])
                        data = data - offset
                    else:
                        print("offset_subtraction requested but no offset found in datafile")

            # --------------------------------------------
            if dark_subtraction and self.parent.darklength:
                darkstart = self.parent.darkstart
                darklength = self.parent.darklength
                darkstop = darkstart + darklength
                darkoffset = np.median( data[darkstart:darkstop] )
                print("masked pixels (dark) subtraction", darkoffset)
                data = data - darkoffset
                

        return data

    # data in number of electrons counters (close to 1 per photon)
    def dataCounts(self,col=0):
        data = self.dataVolts(col)
        data *= 37.152*1000.
        return data
        
                    
    def get( self, name ):
        
        if name in self.__dict__:
            return self.__dict__[name]
        
        return None

    def median( self, n=0, idx=None ):

        if idx is None:
            return np.nanmedian(self.data,axis=1)
        else:
            return np.nanmedian(self.data[idx],axis=1)
    
    def nanmean( self, n=0, idx=None ):

        if idx is None:
            return np.nanmean(self.data,axis=1)
        else:
            return np.nanmean(self.data[idx],axis=1)
    
    def dump( self ):

        for key, val in self.__dict__.items():
            if type(val) is list and len(val) > 10:
                print( key,  '=', val[0], '...' )
            elif type(val) in [ dict ] :
                continue
            else:
                print( key, type(val), ' =', val )

        return True
                
    def weighteddata( self ):
        return self.data * self.weight
                    
# ===================================================================================================================
# DATA Class has header and a list of frames, of type class DATAFRAME

class DATA:

    def __init__( self, file, offsetdigits=5, verbose=False, debug=False ):

        self.associated = None
        
        if type(file) is str:
            file = open( file, 'r' )

        self.filename = file.name

        self.version = file.readline().strip()
        if self.version.startswith('#'):
            self.version = self.version[1:].strip()

        self.datetimestring = file.readline().strip()
        if self.datetimestring.startswith('# time:'):
            if debug:
                print( '*** legacy time' )
            self.datetimestring = self.datetimestring[7:].strip()

        elif self.datetimestring.startswith('# opened:'):
            if debug:
                print( '*** original legacy time' )
            self.datetimestring = self.datetimestring[9:].strip()
            
        else:
            self.datetimestring = self.datetimestring.strip('# ')
                        
        self.weightedadd = True

        self.frames = []

        for line in file:

            line = line.strip()
            if not len(line):
                continue
            
            if line[0] == '#':

                line = line[1:].strip()
                if line.startswith( 'header end' ):
                    break
                
                if '=' in line:
                    line = line.strip()
                    exec( line, self.__dict__ )


        if debug:
            for k, v in self.__dict__.items():
                if not k.startswith('__'):
                    print( k, v )

        # Now we read the data frames
        lines = []
        for line in file:
            lines.append(line)
            if line.startswith( '# END' ):
                self.frames.append( DATAFrame( lines, self, offsetdigits ) )
                lines = []

        file.close()

        # added 8/22/2024
        self.nframes = len(self.frames)

        # And here is a numpy array of all of the frames of data
        self.data = []
        for frame in self.frames:
            self.data.append(frame.data)
        self.data = np.array(self.data)
        
    def dump( self ):

        for key, val in self.__dict__.items():
            if type(val) is list and len(val) > 10:
                print( key,  '=', val[0], '...' )
            elif isinstance(val,FLEXPWM):
                print(val,type(val))
                val.dump()
            elif type(val) in [ dict ] :
                continue
            else:
                print( key, type(val), ' =', val )

        for f in self.frames:
            print( '---------------------------' )
            f.dump()

        return True
                
    def get( self, name ):
        
        if name in self.__dict__:
            return self.__dict__[name]

        return None

    def getlist(self, name):
        vals = []
        for f in self.frames:
            vals.append(f.__dict__[name])
        return vals

    def getset(self,name):
        return set(self.getlist(name))

    def dataVolts(self,frameindex=None,col=0,dark_subtraction=True,offset_subtraction=True,vfs=None, offset=None, average=False):
        if not self.nframes:
            return None
        
        if frameindex is None:
            frameindex = list(range(self.nframes))
            
        if type(frameindex) is list:
            data = []
            for n in frameindex:
                data.append(self.frames[n].dataVolts(col=col,
                                                 dark_subtraction=dark_subtraction,
                                                 offset_subtraction=offset_subtraction,
                                                 vfs=vfs,offset=offset))
            if average and len(frameindex) > 1:
                data = np.average(data,axis=0)
                
            return data

        return self.frames[frameindex].dataVolts(col=col,
                                                 dark_subtraction=dark_subtraction,
                                                 offset_subtraction=offset_subtraction,
                                                 vfs=vfs,offset=offset)
    

    def dataCounts(self,frameindex=None,col=0,dark_subtraction=True,offset_subtraction=True):
        if not self.nframes:
            return None
        
        if frameindex is None:
            frameindex = list(range(self.nframes))
            
        if type(frameindex) is list:
            data = []
            for n in frameindex:
                data.append(self.frames[n].dataCounts())
            return data

        return self.frames[frameindex].dataCounts()

            

    
# =========================================================================================================
# Load LCCD data
class LCCDDATA( DATA ):

    def __init__( self, file, offsetdigits=5, other=None, verbose=False ):
        
        DATA.__init__( self, file, offsetdigits, verbose=verbose )

        # other instrument if any,  associated with this measurement
        self.other = other

        # pixels, in millimeters
        if 'pixelpitch' in self.__dict__:
            self.pixelwidth_ = self.pixelpitch
        else:
            self.pixelwidth_ = 8.0E-3
            
        self.datalength = len(self.frames[0].data[0])

        if verbose: print("creating xpixels")
        self.xpixels = np.linspace( 0, self.datalength, self.datalength )

        if verbose: print("creating defaiult xdata")
        self.xdata = self.xpixels * self.pixelwidth_ 

        # Wavelength coefficients specified
        if 'coefficients' in self.__dict__:
            if verbose: print("creating xdata from retrieved coefficients")
            self.xdata = np.polynomial.polynomial.polyval( self.xpixels, self.coefficients )
            
        if 'wavelength_coefficients' in self.__dict__:
            print("creating xdata from legacy wavelength_coefficients")
            self.coefficients = self.wavelength_coefficients
            self.xdata = np.polynomial.polynomial.polyval( self.xpixels, self.coefficients )
        
        # these are legacy quantities
        try:
            self.mode = list(self.getset('MODE'))[0]
        except Exception as e:
            if verbose: print( 'mode, error', e )
            
        try:
            self.interval = list(self.getset('interval'))[0]
        except Exception as e:
            if verbose: print( 'interval, error', e )
            
        try:
            self.shutter = list(self.getset('shutter'))[0]
        except Exception as e:
            if  verbose: print( 'shutter, error', e )

        try:
            self.clock = list(self.getset('clock'))[0]
        except Exception as e:
            if verbose: print( 'clock, error', e )
            
        try:
            self.elapsedtimes = self.getlist('elapsed')
        except Exception as e:
            if verbose: print( 'elaspedtimes, error', e )


        self.exposure = None

        try:
            if self.identifier == "SeaBreezeDevice":
                self.exposure = self.interval
                self.darkstop = 0
                self.datastop = 2048
                self.vperbit = 1.
                self.vfs = 1.
        except Exception as e:
            if verbose: print( 'identifier, error', e )
            

        if self.exposure is None:
            try:
                self.frame_exposures = [ round(f.frame_exposure,6) for f in self.frames ]
                s = set(self.frame_exposures)
                s = list(s)
                if verbose: print( "set of frame_exposures", s)
                if len(s) == 1:
                    self.exposure = float(s[0])
                    if verbose: print( "set exposure from frame_exposure", self.exposure)
                else:
                    self.exposure = np.median(self.frame_exposures)
                    if verbose: print( "set exposure from median frame_exposure", self.exposure)
            except Exception as e:
                print( 'frame_exposures', e )

        if self.exposure is None:
            try:
                self.shutter_periods = list(self.getset('sh_period'))
                #print( self.shutter_periods)
                s = list(set(self.shutter_periods))
                if len(s) == 1 and not self.exposure:
                    self.exposure = float(s[0])*1.E-6
                    print( "set exposure from shutter period", self.exposure)
            except Exception as e:
                print( 'shutter_periods', e )
            
        if self.exposure is None:
            try:
                self.timer_periods = list(self.getset('timer_period'))
                print( self.timer_periods)
                s = list(set(self.timer_periods))
                if len(s) == 1 and s[0] > 0 and not self.exposure:
                    # timer overrides exposure if present
                    self.exposure = float(s[0])*1.E-6  
                    print( "set exposure from timer period", self.exposure)
            except Exception as e:
                print( 'shutter_period', e )


        for flexpwm_name in [ 'clk', 'sh', 'icg', 'cnvst', 'timer' ]:
            try:                
                self.__dict__[ 'flexpwm_'+flexpwm_name ] = self.extractflexpwm(flexpwm_name,verbose=verbose)
                if verbose: print('dict: flexpwm_'+flexpwm_name, self.__dict__['flexpwm_'+flexpwm_name])
            except Exception as e:
                if (flexpwm_name != 'timer') or verbose:
                    print( 'extract '+flexpwm_name, e )
            
    def trim( self, left = 0, right = -1 ):

        self.xpixels = self.xpixels[left:right]
        self.datalength = len(self.xpixels)

        self.xdata = self.xdata[left:right]            
        self.angles = self.angles[left:right]
        
        for n,frame in enumerate(self.frames):
            frame.data = frame.data[:,left:right]
            
            if 'xdata' in frame.__dicit__:
                frame.__dict__['xdata'] = self.xdata
            if 'angles' in frame.__dicit__:
                frame.__dict__['angles'] = self.angles

    def trim_by_xdata(self, left=None, right=None ):
            
        idx1 = 0
        if left is not None:
            idx1 = np.argmax( self.xdata>=left )

        idx2 = -1
        if right is not None:
            idx2 = 1 + np.where(self.xdata<=right)[0][-1]

        self.trim( idx1, idx2 )

    def extractflexpwm(self,name,verbose=False):
    
        timestep = 1./150.E6
            
        try:
            key = "flexpwm_" + name+"_period"
            if verbose: print( "key", key, self.__dict__[key] )
            if key in self.__dict__:
                vals = self.__dict__[key]
                vals   = vals.split()
                divider = int(vals[4])
                timestep = float(divider)/150.E6
                period = float(vals[0])*timestep

            key = "flexpwm_" + name+"_A"
            if verbose: print( "key", key, self.__dict__[key] )
            if key in self.__dict__:
                vals = self.__dict__[key]
                vals = vals.split()
                onA     = float(vals[5])*timestep
                offA    = float(vals[7])*timestep
                invertA = 'noninverting' not in self.__dict__[key]
                    

            key = "flexpwm_" + name+"_B"
            if verbose: print( "key", key, self.__dict__[key] )
            if key in self.__dict__:
                vals = self.__dict__[key]
                vals = vals.split()
                onB     = float(vals[5])*timestep
                offB    = float(vals[7])*timestep
                invertB = 'noninverting' not in self.__dict__[key]

        except Exception as e:
            print( "key", key )
            print(name, 'not parsed', e)
            return None
                
        return FLEXPWM( name, period, onA, offA, invertA, onB, offB, invertB)
                
# =============================================================================================
def loaddata( filespec, verbose=False ):

    if filespec.endswith('lccd') or filespec.endswith('tcd1304') or filespec.endswith('seabreeze'):
        print( 'loading lccd', filespec )
        data = LCCDDATA(filespec, verbose=verbose)

    else:
        print( 'loading data', filespec )
        data = DATA(filespec, verbose=verbose)
        
    return data

def loaddataset( filespecs, verbose=False ):

    if type(filespecs) is not list:
        filespecs = [ filespecs ]

    dataset = []
    for filespec in filespecs:
        for file in glob.glob(filespec):
            dataset.append(loaddata(file, verbose=verbose ))

    return dataset

def sortdataset( dataset, attr_name ):
    dataset.sort( key=operator.attrgetter( attr_name ) )
    return True

def prunedataset( dataset ):
    out = []
    for d in dataset:
        if len(d.frames):
            out.append(d)
    return out

def patchdataset( dataset, key, value ):
    for d in dataset:
        try:
            d.__dict__[key] = value
        except Exception as e:
            print("failed to set key", key, value, e)
            for key, val in self.__dict__.items():
                print(key + '=' + str(val))
                
            return False
    return True

# ===========================================================================================

def set_xaxis( ax, xmin=None, xmax=None, label=None, color=None, ticfontsize=None, labelfontsize=None, ticspacing=None, minorticspacing=None):

    if xmin is not None:
        ax.set_xlim( left = float(xmin) )
        
    if xmax is not None:
        ax.set_xlim( right = float(xmax) )

    if ticfontsize:
        ax.tick_params(axis='x', labelsize=ticfontsize)

    if ticspacing is not None:
        ax.xaxis.set_major_locator(plt.MultipleLocator(ticspacing))

    if minorticspacing is not None:
        ax.xaxis.set_minor_locator(plt.MultipleLocator(minorticspacing))
        
    if label is not None:        
        if color is not None and labelfontsize is not None:
            ax.set_xlabel( label, color=color, fontsize=labelfontsize )
        elif color is not None:
            ax.set_xlabel( label, color=color )
        elif labelfontsize is not None:
            ax.set_xlabel( label, fontsize=labelfontsize )
        else:
            ax.set_xlabel( label )
        
def set_yaxis( ax, ymin=None, ymax=None, label=None, color=None, ticfontsize=None, labelfontsize=None, ticspacing=None, minorticspacing=None ):

    if ymin is not None and np.isfinite(ymin):
        ax.set_ylim( bottom = float(ymin) )
        
    if ymax is not None and np.isfinite(ymax):
        ax.set_ylim( top = float(ymax) )

    if ticfontsize:
        ax.tick_params(axis='y', labelsize=ticfontsize)
        
    if ticspacing is not None:
        ax.yaxis.set_major_locator(plt.MultipleLocator(ticspacing))

    if minorticspacing is not None:
        ax.yaxis.set_minor_locator(plt.MultipleLocator(minorticspacing))
        
    if label is not None:
        print( "set_yaxis label", label, color)
        if color is not None and labelfontsize is not None:
            ax.set_ylabel( label, color=color, fontsize=labelfontsize )
        elif color is not None:
            ax.set_ylabel( label, color=color )
        elif labelfontsize is not None:
            ax.set_ylabel( label, fontsize=labelfontsize )
        else:
            ax.set_ylabel( label )
        
def set_zaxis( ax, zmin=None, zmax=None, label=None, color=None, ticfontsize=None, labelfontsize=None ):

    if labelfontsize is None:
        labelfontsize = 'medium'
        
    if zmin is not None:
        ax.set_zlim( bottom = zmin )
        
    if zmax is not None:
        ax.set_zlim( top = zmax )

    if ticfontsize:
        ax.tick_params(axis='z', labelsize=ticfontsize)
        
    if label is not None:
        if color is not None and labelfontsize is not None:
            ax.set_zlabel( label, color=color, fontsize=labelfontsize )
        elif color is not None:
            ax.set_zlabel( label, color=color )
        elif labelfontsize is not None:
            ax.set_zlabel( label, fontsize=labelfontsize )
        else:
            ax.set_zlabel( label )

# =============================================================================================
if __name__ == "__main__":

    import argparse

    parser = argparse.ArgumentParser( description='Data reader' )

    parser.add_argument( 'inputs', nargs='*',
                         help = 'one or more datafiles or input statements' )

    parser.add_argument( '--figsize', nargs=2, type=float,  default=(8,5) )
    parser.add_argument( '--dpi', type=float )

    parser.add_argument( '--colors', nargs='*' )

    parser.add_argument( '--darks', nargs='*', help="dark datasets, should match input datafiles in sequence" )

    parser.add_argument( '--labelfont', \
                         choices=['xx-small', 'x-small', 'small', 'medium', 'large', 'x-large', 'xx-large'] )

    parser.add_argument( '--ticfont', \
                         choices=['xx-small', 'x-small', 'small', 'medium', 'large', 'x-large', 'xx-large'] )

    parser.add_argument( '--tight_layout', action='store_true' )

    parser.add_argument( '--sort' )

    parser.add_argument( '--output' )

    parser.add_argument( '--x' )
    parser.add_argument( '--y' )
    parser.add_argument( '--y2' )
    parser.add_argument( '--y3' )
    
    parser.add_argument( '--xlabel' )
    parser.add_argument( '--ylabel' )
    parser.add_argument( '--y2label' )
    parser.add_argument( '--y3label' )
    parser.add_argument( '--zlabel' )
    
    parser.add_argument( '--xmin', type=float )
    parser.add_argument( '--xmax', type=float )
    parser.add_argument( '--logx', action='store_true' )

    parser.add_argument( '--ymin', type=float )
    parser.add_argument( '--ymax', type=float )
    parser.add_argument( '--logy', action='store_true' )

    parser.add_argument( '--y2min', type=float )
    parser.add_argument( '--y2max', type=float )
    parser.add_argument( '--logy2', action='store_true' )
    
    parser.add_argument( '--y3min', type=float )
    parser.add_argument( '--y3max', type=float )
    parser.add_argument( '--logy3', action='store_true' )

    parser.add_argument( '--zmin', type=float )
    parser.add_argument( '--zmax', type=float )
    parser.add_argument( '--logz', action='store_true' )

    parser.add_argument( '--rcount', type=int )
    parser.add_argument( '--ccount', type=int )

    parser.add_argument( '--legend', nargs='*', help='applied  one for each of y,y2,...etc' )
    parser.add_argument( '--outside', action='store_true' )
    parser.add_argument( '--location' )
    
    parser.add_argument( '--title' )
    parser.add_argument( '--notitle', action='store_true' )

    parser.add_argument( '--print', nargs='*' )

    parser.add_argument( '--dump', action='store_true' )
    parser.add_argument( '--list', action='store_true' )

    parser.add_argument( '--grid', action='store_true' )
    parser.add_argument( '--minorgrid', action='store_true' )

    parser.add_argument( '--markerstyle')
    parser.add_argument( '--markersize', type=float)
    parser.add_argument( '--markeralpha',type=float)
    

    parser.add_argument( '--statements', nargs='*' )
    parser.add_argument( '--morestatements', nargs='*' )
    
    parser.add_argument( '--debug', action='store_true' )
    parser.add_argument( '--verbose', action='store_true' )
    parser.add_argument( '--quiet', action='store_true' )

    parser.add_argument( '--nographics', action='store_true' )
    
    args = parser.parse_args()

    # -------------------------------------------
    dataset = []
    statements = []
    darkset = []
    
    # -------------------------------------------
    # dataset(s)
    
    n = 0
    for n,filespec in enumerate(args.inputs):
        if '=' in filespec:
            statements = args.inputs[n:]
            break
        for file in glob.glob(filespec):
            if args.verbose: print( 'loading', file )
            try:
                dataset.append(loaddata(file, verbose=args.verbose ))
            except Exception as e:
                print("failed to load", file, e)
            
    print('dataset', len(dataset) )
    
    datasets = dataset

    # -------------------------------------------
    if args.darks:

        darkset = []
        for n,filespec in enumerate(args.darks):
            for file in glob.glob(filespec):
                print( 'loading', file )
                darkset.append(loaddata(file, verbose=args.verbose ))

        print('darkset', len(darkset) )

    # -------------------------------------------
    if args.statements is not None:
        for s in args.statements:
            s = s.strip()
            statements.append(s)

    if args.morestatements is not None:
        for s in args.morestatements:
            s = s.strip()
            statements.append(s)
    
    # ===============================================
    if args.list:
        
        print( 'list' )
        for d in dataset:
            print( d.filename )

        if len(darkset):
            print( 'dark' )
            for d in darkset:
                print( d.filename )
            
    # ===============================================
    if args.dump:

        print( 'dataset', len(dataset) )
        for n,d in enumerate(dataset):
            print( '*********************' )
            d.dump()
            
        if len(darkset):
            print( 'darkset', len(darkset) )
            for n,d in enumerate(darkset):
                print( '*********************' )
                d.dump()
            
    # ===============================================

    histogram_data = None
    histogram_range = None
    histogram_bins = None

    x = None
    y = None
    yscatter = None
    xdashed = None
    ydashed = None
    ydashstyle = "dashed"

    ysaturate = None
    ysaturate_pluse = 0

    yevery = None
    
    y2 = None
    y2scatter = None
    x2dashed = None
    y2dashed = None
    
    y3 = None
    y3scatter = None
    x3dashed = None
    y3dashed = None
    
    z = None

    image = None
    surface = None
    rcount = None
    ccount = None

    shade_limits=None
    shade_color='gray'
    shade_alpha=0.25

    markerstyle = "o"
    markersize = 15
    markeralpha = 0.6
    
    legend = None
    legendtitle = None

    xmin = None
    xmax = None
    xlabel = None
    xtic_spacing = None
    xminortic_spacing = None

    ymin = None
    ymax = None
    ylabel = None
    ytic_spacing = None
    yminortic_spacing = None
    ylabelcolor = None

    y2min = None
    y2max = None
    y2label = None
    y2labelcolor = None

    y3min = None
    y3max = None
    y3label = None

    zmin = None
    zmax = None
    zlabel = None

    elevation = None
    azimuth = None

    cmap = 'jet'
    
    text = None
    text_x = 0.98
    text_y = 0.98
    text_z = 0.5
    text_horizontal = 'right'
    text_vertical = 'top'
    textcolor=None

    log = False

    location=None

    # ===============================================
    for s in statements:

        s = s.strip()            
        if args.verbose:
            print( '* statement:', s )

        if '\\_' in s:
            s=s.replace('\\_', ' ')
            if args.verbose:
                print( '* statement =>', s )
            
        key = None
        value = None
        if '=' in s:
            key,value = s.split('=',maxsplit=1)
            key = key.strip()
            value = value.strip()

        if s.startswith( '#' ):
            print( s )

        elif key and len(key) and value == '?':
            found = False
            if key in globals():
                print( '# globals()' )
                dumpdict( globals(), key )
                found = True
            if key in locals():
                print( '# locals()' )
                dumpdict( locals(), key )
                found = True
            if not found:
                print( 'not found', key )

        elif key == '?':
            print( '#-----------------------' )
            print( '# globals()' )
            dumpdict( globals() )

            print( '#-----------------------' )
            print( '# locals()' )
            dumpdict( locals() )

        elif len(s):
            if args.verbose:
                print( '* exec:', s )
            if not args.quiet:
                print(s)
            exec( s )


    if args.nographics:
        exit()
        
    # ===============================================
    # ranges
    if x is not None:
        if xmin is None:
            xmin = float(np.nanmin(x))
        if xmax is None:
            xmax = float(np.nanmax(x))

    if y is not None:
        if ymin is None:
            ymin = float(np.nanmin(y))
        if ymax is None:
            ymax = float(np.nanmax(y))

    elif yscatter is not None:
        if ymin is None:
            ymin = float(np.nanmin(yscatter))
        if ymax is None:
            ymax = float(np.nanmax(yscatter))

    elif ydashed is not None:
        if ymin is None:
            ymin = float(np.nanmin(ydashed))
        if ymax is None:
            ymax = float(np.nanmax(ydashed))
            
    # ----------------------------------------
    if y2 is not None:
        if y2min is None:
            y2min = float(np.nanmin(y2))
        if y2max is None:
            y2max = float(np.nanmax(y2))
                
    elif y2scatter is not None:
        if y2min is None:
            y2min = float(np.nanmin(y2scatter))
        if ymax is None:
            y2max = float(np.nanmax(y2scatter))

    # ----------------------------------------
    if y3 is not None:
        if y3min is None:
            y3min = float(np.nanmin(y3))
        if y3max is None:
            y3max = float(np.nanmax(y3))

    elif y3scatter is not None:
        if y3min is None:
            y3min = float(np.nanmin(y3scatter))
        if ymax is None:
            y3max = float(np.nanmax(y3scatter))
            
    # ----------------------------------------
    if z is not None:
        if zmin is None:
            zmin = float(np.nanmin(z))
        if zmax is None:
            zmax = float(np.nanmax(z))

    #  overrides
    if args.x:
        x = args.x
    if args.y:
        y = args.y
    if args.y2:
        y2 = args.y2
    if args.y3:
        y3 = args.y3
        
    if args.xmin:
        xmin = args.xmin
    if args.xmax:
        xmax = args.xmax
    if args.xlabel:
        xlabel = args.xlabel

    if args.ymin:
        ymin = args.ymin
    if args.ymax:
        ymax = args.ymax
    if args.ylabel:
        ylabel = args.ylabel

    if args.y2min:
        y2min = args.y2min
    if args.y2max:
        y2max = args.y2max
    if args.y2label:
        y2label = args.y2label

    if args.y3min:
        y3min = args.y3min
    if args.y3max:
        y3max = args.y3max
    if args.y3label:
        y3label = args.y3label

    if args.zmin:
        zmin = args.zmin
    if args.zmax:
        zmax = args.zmax
    if args.zlabel:
        zlabel = args.zlabel

    if args.legend:
        legend = args.legend

    if args.location:
        location = args.location

    if args.markerstyle:
        markerstyle = args.markerstyle
        
    if args.markersize:
        markersize = args.markersize
        
    if args.markeralpha:
        markeralpha = args.markeralpha
        
        
    # surface parameters
    if surface is not None:
        if args.rcount is not None:
            rcount = args.rcount
        if args.ccount is not None:
            ccount = args.ccount
            
    # ===============================================
    # graph

    if histogram_data is None:

        if x is None:
            print( "need to specify x=something, try --list or --dump" )
            raise ValueError( "no x specified" )
    
        elif y is None and yscatter is None:
            print( "need to specify y=something, try --list or --dump" )
            raise ValueError( "no y specified" )


    # --------------------------------------------------------
    if surface is not None:
        if image is not None:
            raise ValueError( 'set image or surface, not both' )

        x_2d, y_2d = np.meshgrid( x, y )
        
        #fig = plt.figure( figsize=(8,5) )
        fig = plt.figure( figsize=args.figsize )

        ax1 = fig.add_subplot(111, projection='3d' )

        if text is None:
            fig.subplots_adjust(left=0, right=1, bottom=0, top=1)        
        else:
            fig.subplots_adjust(left=0.1, right=0.8, bottom=0.2, top=0.9 )

        if rcount is None:
            rcount = surface.shape[0]
        if ccount is None:
            ccount = surface.shape[1]
            
        if zmin is not None or zmax is not None:
            #plot = ax1.plot_surface(x_2d, y_2d, np.flipud(surface), rcount=rcount, ccount=ccount, cmap=cmap, vmin=zmin, vmax=zmax)
            plot = ax1.plot_surface(x_2d, y_2d, surface, rcount=rcount, ccount=ccount, antialiased=False, cmap=cmap, vmin=zmin, vmax=zmax)
        else:
            #plot = ax1.plot_surface(x_2d, y_2d, np.flipud(surface), rcount=rcount, ccount=ccount, cmap=cmap)
            plot = ax1.plot_surface(x_2d, y_2d, surface, rcount=rcount, ccount=ccount, antialiased=False, cmap=cmap)

        if elevation is not None and azimuth is not None:
            ax1.view_init(elevation, azimuth)
        elif elevation is not None :
            ax1.view_init(elev=elevation)
        elif azimuth is not None :
            ax1.view_init(azim=azimuth)

        set_xaxis( ax1, xmin, xmax, xlabel, ticfontsize=args.ticfont, labelfontsize=args.labelfont )
        set_yaxis( ax1, ymin, ymax, ylabel, ticfontsize=args.ticfont, labelfontsize=args.labelfont )
        set_zaxis( ax1, zmin, zmax, zlabel, ticfontsize=args.ticfont, labelfontsize=args.labelfont )

        if text is not None:
            print( "adding text", text, "x", text_x, "y", text_y, "horizontal",text_horizontal,"vertical",text_vertical)
            ax1.text( text_x, text_y, text_z,
                      text,
                      horizontalalignment=text_horizontal,
                      verticalalignment=text_vertical,
                      transform=ax1.transAxes)
            
    # --------------------------------------------------------
    elif image is not None:

        if surface is not None:
            raise ValueError( 'set image or surface, not both' )

        extent = ( min(x), max(x), min(y), max(y) )
        #x_2d, y_2d = np.meshgrid(wavelengths,xdata)

        aspect = (extent[1] - extent[0])/np.abs(extent[3] - extent[2])

        norm = colors.Normalize(vmin=zmin, vmax=zmax, clip=True)
        mapper = cm.ScalarMappable(norm=norm, cmap=cmap )

        #fig = plt.figure( figsize=(8,5) )
        fig = plt.figure( figsize=args.figsize )

        ax1 = fig.add_subplot(111)
        fig.subplots_adjust(left=0.1, right=0.8, bottom=0.2, top=0.9 )

        #im = ax1.imshow( image, aspect=aspect, extent=extent, cmap=cmap, vmin=zmin, vmax=zmax )

        im = ax1.imshow( np.flipud(image), interpolation='nearest', aspect=aspect, extent=extent, cmap=cmap, vmin=zmin, vmax=zmax )

        cbar = plt.colorbar(mappable=mapper, ax=ax1 )

        set_xaxis( ax1, xmin, xmax, xlabel, ticfontsize=args.ticfont, labelfontsize=args.labelfont )
        set_yaxis( ax1, ymin, ymax, ylabel, ticfontsize=args.ticfont, labelfontsize=args.labelfont)

        if zlabel:
            cbar.ax.set_ylabel( zlabel, fontsize=args.labelfont)


        if text is not None:
            print( "adding text", text, "x", text_x, "y", text_y, "horizontal",text_horizontal,"vertical",text_vertical)
            ax1.text( text_x, text_y, text,
                      color='white',
                      horizontalalignment=text_horizontal,
                      verticalalignment=text_vertical,
                      transform=ax1.transAxes)
            
    # --------------------------------------------------------
    elif histogram_data is not None:

        if histogram_range is None:
            histogram_range = [np.min(histogram_data), np.max(histogram_data)]

        if histogram_bins is None:
            histogram_bins = 100
            
        if 'histogram_median' not in locals():
            histogram_median = np.median(histogram_data)
            
        histogram_std = np.std(histogram_data)
            
        fig = plt.figure( figsize=args.figsize )
        ax  = fig.add_subplot(111)

        if args.colors is not None and len(args.colors):
            ax.set_prop_cycle(color=args.colors)
        
        ax.hist(histogram_data, bins=histogram_bins, range=histogram_range, 
                     color='skyblue', edgecolor='black', alpha=0.7)
        
        ax.axvline(histogram_median, color='darkorange', linestyle='-', linewidth=2,
                        label=f'Median: {histogram_median:.4f}  (std {histogram_std:.4f})')

        if xmin is not None or xmax is not None:
            if xmin is None:
                xmin = histogram_range[0]
            if xmax is None:
                xmax = histogram_range[-1]
            ax.set_xlim(xmin, xmax)

        if xlabel:
            ax.set_xlabel(xlabel)

        if ylabel:
            ax.set_ylabel(ylabel)

        if args.title:
            ax.set_title(args.title)
            
        # Simplified legend for histogram
        if legend or True: # Always show to display the median label
            if args.outside:
                if not args.tight_layout:
                    box = ax.get_position()
                    ax.set_position([box.x0, box.y0, box.width * 0.8, box.height])                
                ax.legend(loc='center left', bbox_to_anchor=(1, 0.5), title=legendtitle)
            elif location:
                ax.legend(loc=location, title=legendtitle)
            else:
                ax.legend(title=legendtitle)

        if text is not None:
            print( "adding text", text, "x", text_x, "y", text_y, "horizontal",text_horizontal,"vertical",text_vertical)
            ax.text( text_x, text_y, text,
                     color=textcolor,
                     horizontalalignment=text_horizontal,
                     verticalalignment=text_vertical,
                     transform=ax.transAxes)
    
    # --------------------------------------------------------
    else:
        #fig = plt.figure( figsize=(8,5) )
        fig = plt.figure( figsize=args.figsize )
    
        ax1 = fig.add_subplot(111)

        if args.colors is not None and len(args.colors):
            ax1.set_prop_cycle(color=args.colors)
    
        lns = []
        dashedlines = []
        scatterpaths = []

        if x is not None:
            if type(x) is not list:
                x = [x]
        
        # Primary Data is graphed as lines, or dashes or scatter points
        if y is not None:
            if type(y) is not list:
                y = [y]

            for n_,y_ in enumerate(y):
                if y_ is not None:
                    x_ = x[n_] if n_ < len(x) else x[0]
                    l_ = ax1.plot( x_, y_ )
                    lns += l_

        # Dashed line without xdashed, this is data
        if ydashed is not None:

            if type(ydashed) is not list:
                ydashed = [ydashed]

            if xdashed is None:
                for n_,y_ in enumerate(ydashed):
                    if y_ is not None:
                        x_ = x[n_] if n_ < len(x) else x[0]
                        l_ = ax1.plot( x_, y_, linestyle=ydashstyle, linewidth=1., alpha=0.5, zorder=2 )
                        lns += l_

            else:
                if type(xdashed) is not list:
                    xdashed = [xdashed]

                for x_,y_ in zip(xdashed,ydashed):
                    if y_ is not None and x_ is not None:
                        l_ = ax1.plot( x_, y_, linestyle=ydashstyle, linewidth=1., alpha=0.5, zorder=2 )
                        lns += l_

        # Scatter uses the same color as data if given
        if yscatter is not None:
            if type(yscatter) is not list:
                yscatter = [yscatter]

            if len(yscatter) == len(lns):
                for n,y_ in enumerate(yscatter):
                    x_ = x[n] if n < len(x) else x[0]
                    if ysaturate is not None:
                        npts=len(np.where(y_<ysaturate)[0])+ysaturate_plus
                        x_ = x_[:npts]
                        y_ = y_[:npts]
                    if yevery is not None:
                        x_ = x_[::yevery]
                        y_ = y_[::yevery]
                    s_ = ax1.scatter( x_, y_, s=markersize, color=lns[n].get_color(), marker=markerstyle, alpha=markeralpha, zorder=3 )
                    scatterpaths.append(s_)
                    lns[n].set_linewidth(2.)
                    lns[n].set_zorder(1.5)
                    
            else:
                for n_,y_ in enumerate(yscatter):
                    x_ = x[n_] if n_ < len(x) else x[0]
                    s_ = ax1.scatter( x_, y_, s=markersize, c=ax1._get_lines.get_next_color(), marker=markerstyle, alpha=markeralpha )
                    scatterpaths.append(s_)

        set_xaxis( ax1, xmin, xmax, xlabel, ticfontsize=args.ticfont, labelfontsize=args.labelfont,
                   ticspacing=xtic_spacing, minorticspacing=xminortic_spacing )
        
        if len(lns) == 1:
            set_yaxis( ax1, ymin, ymax, ylabel, lns[0].get_color(),
                           ticfontsize=args.ticfont, labelfontsize=args.labelfont,
                           ticspacing=ytic_spacing, minorticspacing=yminortic_spacing)
        else:
            set_yaxis( ax1, ymin, ymax, ylabel, ylabelcolor,
                       ticfontsize=args.ticfont, labelfontsize=args.labelfont,
                       ticspacing=ytic_spacing, minorticspacing=yminortic_spacing)

        if args.logy:
            ax1.set_yscale('log')

        if args.logx:
            ax1.set_xscale('log')
        #  ------------------------------------------------------------
        if y2 is not None or y2scatter is not None:
            print("processing y2")
            ax2 = ax1.twinx()
            #ax2._get_lines.prop_cycler = ax1._get_lines.prop_cycler

            ny = len(lns)
            if y2 is not None:
                if type(y2) is not list:
                    y2 = [y2]

                for y_ in y2:
                    l_ = ax2.plot( x, y_, ax1._get_lines.get_next_color() )
                    lns += l_

            # Dashed line without xdashed, this is data
            if y2dashed is not None:

                if type(y2dashed) is not list:
                    y2dashed = [y2dashed]

                if x2dashed is None:
                    for y_ in y2dashed:
                        if y_ is not None:
                            l_ = ax2.plot( x, y_, linestyle='dashed' )
                            lns += l_

                else:
                    if type(x2dashed) is not list:
                        xdashed = [x2dashed]

                    for x_,y_ in zip(x2dashed,y2dashed):
                        if y_ is not None and x_ is not None:
                            l_ = ax2.plot( x_, y_, linestyle='dashed' )
                            lns += l_

                    
            # Scatter uses the same color as data if given
            if y2scatter is not None:
                if type(y2scatter) is not list:
                    y2scatter = [y2scatter]

                if len(y2scatter) == len(lns)-ny:
                    for n,y_ in enumerate(y2scatter,start=ny):
                        s_ = ax2.scatter( x, y_, s=markersize, color=lns[n].get_color(), marker=markerstyle, alpha=markeralpha )
                        scatterpaths.append(s_)
                        lns[n].set_linewidth(3.)

                else:
                    for y_ in y2scatter:
                        s_ = ax2.scatter( x, y_, s=markersize, c=ax1._get_lines.get_next_color(), marker=markerstyle, alpha=markeralpha )
                        scatterpaths.append(s_)

            if len(lns) > ny:
                set_yaxis( ax2, y2min, y2max, y2label, lns[ny].get_color(), ticfontsize=args.ticfont, labelfontsize=args.labelfont )
            else:
                set_yaxis( ax2, y2min, y2max, y2label, y2labelcolor, ticfontsize=args.ticfont, labelfontsize=args.labelfont )

            if args.logy2:
                ax2.set_yscale('log')

            #  ------------------------------------------------------------
            if y3 is not None:

                print("processing y3")
                
                fig.subplots_adjust(bottom=0.1,top=0.9,right=0.75)

                ax3 = ax1.twinx()
                ax3.spines["right"].set_position( ("axes",1.2) )
                make_patch_spines_invisible(ax3)
                ax3.spines["right"].set_visible(True)

                ny = len(lns)
                if y3 is not None:
                    if type(y3) is not list:
                        y3 = [y3]

                    for y_ in y3:
                        l_ = ax3.plot( x, y_, ax1._get_lines.get_next_color() )
                        lns += l_

                # Dashed line without xdashed, this is data
                if y3dashed is not None:

                    if type(y3dashed) is not list:
                        y3dashed = [y3dashed]

                    if x3dashed is None:
                        for y_ in y3dashed:
                            if y_ is not None:
                                l_ = ax3.plot( x, y_, linestyle='dashed' )
                                lns += l_

                    else:
                        if type(x3dashed) is not list:
                            x3dashed = [x3dashed]

                        for x_,y_ in zip(x3dashed,y3dashed):
                            if y_ is not None and x_ is not None:
                                l_ = ax3.plot( x_, y_, linestyle='dashed' )
                                lns += l_

                if y3scatter is not None:
                    if type(y3scatter) is not list:
                        y3scatter = [y3scatter]

                    if len(lns) > ny:
                        for n,y_ in enumerate(y3scatter,start=ny):
                            s_ = ax3.scatter( x, y_, s=markersize, color=lns[n].get_color(), marker=markerstyle, alpha=markeralpha )
                            scatterpaths.append(s_)
                            lns[n].set_linewidth(3.)

                    else:
                        for y_ in y3scatter:
                            s_ = ax3.scatter( x, y_, s=markersize, marker=markerstyle, alpha=markeralpha )
                            scatterpaths.append(s_)
                            

                if len(lns) > ny:
                    set_yaxis( ax3, y3min, y3max, y3label, lns[ny].get_color(), ticfontsize=args.ticfont, labelfontsize=args.labelfont )
                else:
                    set_yaxis( ax3, y3min, y3max, y3label, None, ticfontsize=args.ticfont, labelfontsize=args.labelfont )

                if args.logy3:
                    ax3.set_yscale('log')


        if shade_limits is not None:
            ax1.axhspan(shade_limits[0], shade_limits[1], color=shade_color, alpha=shade_alpha, zorder=1)
            
        if legend:
            if args.outside:
                if not args.tight_layout:
                    box = ax1.get_position()
                    ax1.set_position([box.x0, box.y0, box.width * 0.8, box.height])                
                ax1.legend(lns, legend, loc='center left', bbox_to_anchor=(1, 0.5), title=legendtitle)
            elif location:
                ax1.legend( lns, legend, loc=location, title=legendtitle)
            else:
                ax1.legend( lns, legend, title=legendtitle)

        if text is not None:
            print( "adding text", text, "x", text_x, "y", text_y, "horizontal",text_horizontal,"vertical",text_vertical)
            ax1.text( text_x, text_y, text,
                      color=textcolor,
                      horizontalalignment=text_horizontal,
                      verticalalignment=text_vertical,
                      transform=ax1.transAxes)

    # ========================================================================
    if args.minorgrid:
        ax1.minorticks_on()
        ax1.grid(visible=True,which='both',axis='both',linestyle='--')

    elif args.grid:
        ax1.grid(visible=True,which='major',axis='both',linestyle='-')

    if args.title:
        plt.title(args.title)

    if args.tight_layout:
        fig.tight_layout(h_pad=1.0)

    if args.output:
        print( 'saving to', args.output )
        if args.dpi is not None:
            plt.savefig( args.output, dpi=args.dpi )
        else:
            plt.savefig( args.output )
            
    else:
        plt.show()
        
