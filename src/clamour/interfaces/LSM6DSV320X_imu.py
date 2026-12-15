import smbus2
import time
from typing import Literal 
import numpy as np

from .imu import IMU, RawIMUSample

######################## DATASHEET CONFIGURATION BITS FOR IMU ########################
# ODR bit value to set for a desired rate in Hz 
# Applies for the CTRL1 and CTRL2 registers (accel and gyro) 
# NOTE Not all rates are compatible with all modes 
# Although high-performance mode is compatible with all rates
# Currently only supporting high-perf so it's ok, but careful in the future 
ODR_FROM_HZ = {1.875: 0b0001,
                7.5:   0b0010, 
                15:    0b0011,
                30:    0b0100,
                60:    0b0101,
                120:   0b0110,
                240:   0b0111,
                480:   0b1000,
                960:   0b1001,
                1920:  0b1010,
                3840:  0b1011,
                7680:  0b1100}

# CTRL6 bits to set depending on desired DPS range for the Gyro 
# Bit in position 4 is needed for correct operation of device (see p.69)
GYRO_DPS_SCALE_BITS = {250:  0b1001, 
                        500:  0b1010,
                        1000: 0b1011, 
                        2000: 0b1100, 
                        4000: 0b1101}

# CTRL8 bits to set depending on accelerometer scale in gs 
ACCEL_SCALE_BITS = {2:  0b00, 
                    4:  0b01, 
                    8:  0b10, 
                    16: 0b11}

# CONVERSION FACTORS mg/LSB and mdps/LSB (p.12) DEPENDING ON SCALES 
GYRO_SCALE_CONVERSION = {250:  8.75, 
                            500:  17.50,
                            1000: 35, 
                            2000: 70, 
                            4000: 140}
ACCEL_SCALE_CONVERSION = {2:  0.061, 
                            4:  0.122, 
                            8:  0.244, 
                            16: 0.488}

# SFLP_ODR (5Eh) SFLP_GAME_ODR_[2:0] bits for a rate in Hz (p.149). SFLP can't run above 480Hz
SFLP_ODR_FROM_HZ = {15:  0b000,
                    30:  0b001,
                    60:  0b010,
                    120: 0b011,
                    240: 0b100,
                    480: 0b101}

def uint16_to_int16(value:int)->int: 
    """
    Converts an unsigned 2-byte int to a signed int, following two's complement 
    """ 
    return value - 0x10000 if value & 0x8000 else value

class LSM6DSV320X(IMU): 
    # Bias (general fixed rough values for the class) 
    # Clamour uses the values in config.py, not here. These are just for testing when importing this file.
    # convert_accel_bytes_to_mgs() and convert_gyro_bytes_to_mdps() have params to return or not bias compensated values for this. 
    # as GTSAM will use non-compensated values so it can apply it's own estimated bias 
    accel_bias = np.array([-1.9653053938720833, -14.595203153973426, -2.6589320093328133])
    gyro_bias  = np.array([-376.4132487893914, -21.328286579486857,-206.75801625034532])
    
    def __init__(self, ODR_rate:Literal['7.5', 15, 30, 60, 120, 240, 480, 960, 1920, 3840, 7680], accelerometer_scale:Literal[2,4,8,16], gyro_dps_scale: Literal[250,500,1000,2000,4000],
                 SDO_state:bool,  i2c_bus:int=1): 
        """
        I2C interface with the LSM6DSV320X IMU. 

        IMPORTANT CONSIDERATIONS: 
        - ALWAYS USE WITH A CONTEXT MANAGER 
        - Only supporting high performance mode accel/gyro
        - On instanciation, ensure args are defined according to manual. No internal safeguards. 
        - Accel/gyro values are always returned in **mg** and **mdps** units 
            - Values are always scale-corrected
            - Bias correction is optional so they can be applied by an external estimator if desired (ex: GTSAM). See class attributes.
        - **Wait 2s stationnary on init** for SFLP attitude estimation to calibrate (else, `get_attitude` will be inaccurate)
            
        ARGS: 
        - ODR_rate: Output Data Rate in Hz (must match High Perf mode see p.65 manual)
        - accelerometer_scale: Full scale of the accelerometer measurements in g's 
        - gyro_dps_scale: Full scale of the gyro measurements in dps 
        - SDO_state: True for 'HIGH' and False for 'LOW', defines the Target Address 
        - i2c_bus: I2C bus, 1 by default 
        """
        self._sample_rate_hz = float(ODR_rate)
        self._accel_scale_factor_mg = np.array([
            [1.0017558373609916, 0.0, 0.0],
            [0.006256910346063383, 1.0018358510192535, 0.0],
            [-0.0050975506470306515, -0.000828014063373834, 1.0032780653565945],
        ], dtype=float)
        self._gyro_scale_factor_mdps = np.eye(3, dtype=float)
        # A FIFO read can end in the middle of an accel/gyro/timestamp group.
        # Retain only that one partial group for the next read; this is constant
        # space and avoids losing valid samples at arbitrary FIFO read boundaries.
        self._fifo_partial_tag_count: int | None = None
        self._fifo_partial_sample: list[object | None] | None = None
        self.TAD = 0x6A if not SDO_state else 0x6B 
        self.bus = smbus2.SMBus(i2c_bus)
        # Global reset (SW_POR in FUNC_CFG_ACCESS) so every session starts from power-up defaults,
        # as register contents (banks, embedded functions, pages) persist across sessions while powered
        try:
            self.bus.write_byte_data(self.TAD, 0x01, 1<<2)
        except OSError:
            pass # The device may not ACK while resetting
        # Reset duration isn't specified in the datasheet: poll WHO_AM_I until the device responds
        deadline = time.monotonic() + 0.5
        while not self.validate_connection(report_errors=False):
            if time.monotonic() > deadline:
                self.validate_connection() # Report the failure cause
                raise RuntimeError("Could not validate connection to the LSM6DSV320X IMU.")
            time.sleep(0.005)
        self.configure(accelerometer_scale, gyro_dps_scale, ODR_rate)
        print("SUCCESSFULLY CONNECTED TO IMU, WAIT 2s FOR ATTITUDE READINGS TO CALIBRATE!")

    def __enter__(self):
        return self 

    def __exit__(self, exc_type, exc_val, exc_tb): 
        self.close()

    def close(self) -> None:
        self.bus.close()

    def __del__(self): 
        try: 
            self.bus.close() 
        except: 
            pass

    ### ACCEL/GYRO CALIBRATION VALUES: calibrated_measure = scale_factor @ (raw_measure-bias)
    ## NOTE THESE ARE PRELIMINARY & SPECIFIC TO THE UNIQUE PHYSICAL UNIT THEY WERE CALCULATED FOR! (2026-09-10)
    ## Clamour overwrites the scale factor with the definition in config.py. These are rough placeholders for the class
    @property
    def accel_scale_factor_mg(self):
        return self._accel_scale_factor_mg

    @accel_scale_factor_mg.setter
    def accel_scale_factor_mg(self, value: np.ndarray) -> None:
        self._accel_scale_factor_mg = self._validated_scale_factor(value, "accelerometer")

    @property
    def gyro_scale_factor_mdps(self):
        return self._gyro_scale_factor_mdps

    @gyro_scale_factor_mdps.setter
    def gyro_scale_factor_mdps(self, value: np.ndarray) -> None:
        self._gyro_scale_factor_mdps = self._validated_scale_factor(value, "gyroscope")

    @staticmethod
    def _validated_scale_factor(value: np.ndarray, sensor_name: str) -> np.ndarray:
        scale_factor = np.asarray(value, dtype=float)
        if scale_factor.shape != (3, 3):
            raise ValueError(f"{sensor_name} scale factor must have shape (3, 3), got {scale_factor.shape}")
        if not np.all(np.isfinite(scale_factor)):
            raise ValueError(f"{sensor_name} scale factor must contain only finite values")
        return scale_factor.copy()

    @property
    def accel_covar_density_mg(self):
        return 0.060**2    # VALUE SPECIFIC TO LOW-G, HIGH-PERF mode! Units: (mg**2)*s 

    @property
    def gyro_covar_density_mg(self):
        return 3.8**2 # Units: (mdps**2)*s

    @property
    def fifo_capacity_words(self) -> int:
        return 256

    @property
    def timestamp_tick_ns(self) -> float:
        return 21_700

    @property
    def timestamp_counter_bits(self) -> int:
        return 32

    @property
    def sample_rate_hz(self) -> float:
        return self._sample_rate_hz

    @staticmethod
    def _apply_scalar_calibration(x:float, y:float, z:float, bias:np.ndarray,
                                  scale_factor:np.ndarray, apply_bias:bool)->np.ndarray:
        """
        Apply bias correction and a 3x3 scale-factor matrix without NumPy matrix multiplication.

        FIFO conversion runs once per sensor-axis sample. Scalar arithmetic avoids creating an intermediate 
        input vector and dispatching a small matrix multiplication for every sample. 
        While remaining equivalent to the equation calibrated_measure = scale_factor @ (raw_measure-bias)
        """
        if apply_bias:
            x -= bias[0]
            y -= bias[1]
            z -= bias[2]

        calibrated_x = (scale_factor[0, 0] * x +
                        scale_factor[0, 1] * y +
                        scale_factor[0, 2] * z)
        calibrated_y = (scale_factor[1, 0] * x +
                        scale_factor[1, 1] * y +
                        scale_factor[1, 2] * z)
        calibrated_z = (scale_factor[2, 0] * x +
                        scale_factor[2, 1] * y +
                        scale_factor[2, 2] * z)
        return np.array([calibrated_x, calibrated_y, calibrated_z])

    def convert_accel_bytes_to_mgs(self, x:int, y:int, z:int, apply_bias:bool)->np.ndarray: 
        """
        Convert packed unsigned 16-bit XYZ words to signed, calibrated, mgs in vector format.
        Set **apply_bias** to False to NOT correct for bias (ex: if using GTSAM, the FG will apply the ConstantBias on it's end)
        """
        return self._apply_scalar_calibration(
            self.LSB_TO_MG * uint16_to_int16(x),
            self.LSB_TO_MG * uint16_to_int16(y),
            self.LSB_TO_MG * uint16_to_int16(z),
            self.accel_bias,
            self.accel_scale_factor_mg,
            apply_bias,
        )

    def convert_gyro_bytes_to_mdps(self, pitch:int, roll:int, yaw:int, apply_bias:bool)->np.ndarray: 
        """
        Convert packed unsigned 16-bit XYZ words to signed, calibrated, mdps in vector format.
        Set **apply_bias** to False to NOT correct for bias (ex: if using GTSAM, the FG will apply the bias on it's end)
        """
        return self._apply_scalar_calibration(
            self.LSB_TO_MDPS * uint16_to_int16(pitch),
            self.LSB_TO_MDPS * uint16_to_int16(roll),
            self.LSB_TO_MDPS * uint16_to_int16(yaw),
            self.gyro_bias,
            self.gyro_scale_factor_mdps,
            apply_bias,
        )

    def validate_connection(self, report_errors:bool=True):
        """
        Reads the WHO_AM_I register (0x0F) and checks it's value to confirm if a connection is properly established.
        """
        try:
            check = (self.bus.read_byte_data(self.TAD, 0x0F) == 0x73)
        except Exception as e:
            if report_errors: print(f"IMU validate connection raised: {e}")
            check = False 
        return check 

    def configure(self, accel_scale:int, gyro_scale:int, ODR_rate:int): 
        """
        Configures the settings of the IMU and the internal dependent conversion factors. Args are taken from __init__
        
        NOTE 1: **Currently only supporting high performance mode accel/gyro**

        NOTE 2: **WAIT 1.5S WHILE STATIC BEFORE READING SFLP ATTITUDE, required for calibration**
        
        Affects the following registers: 
        - CTRL3 (0x12) 
        - CTRL1 (0x10) 
        - CTRL2 (0x11) 
        - CTRL6 (0x15)
        - CTRL8 (0x17) 
        - FUNCTIONS_ENABLE (0x50)
        """
        ### Ensure BDU and IF_INC are turned on in the CTRL3 reg as we depend on these in this class. 
        if self.bus.read_byte_data(self.TAD, 0x12)!=0x44: self.bus.write_byte_data(self.TAD, 0x12, 0x44)

        ### Some configs need to be done with the accelerometer and gyro in power down mode, so we first turn them off 
        self.bus.write_byte_data(self.TAD, 0x10, 0x00)
        self.bus.write_byte_data(self.TAD, 0x11, 0x00) 

        ### CTRL6 (0x15) Gyro bandwidth 
        lpf1_bw = 0b0000 # NOTE low passfilter tuning NOT DONE, this is default 
        fs_g    = GYRO_DPS_SCALE_BITS[gyro_scale] 
        self.LSB_TO_MDPS = GYRO_SCALE_CONVERSION[gyro_scale]
        self.bus.write_byte_data(self.TAD, 0x15, lpf1_bw<<4|fs_g)

        ### CTRL8 (0x17) Accelerometer scale 
        # NOTE currently not touching HP_LPF2_XL_BW_2 
        self.LSB_TO_MG = ACCEL_SCALE_CONVERSION[accel_scale]
        fs_xl = ACCEL_SCALE_BITS[accel_scale] 
        self.bus.write_byte_data(self.TAD, 0x17, fs_xl) 

        ### Accelerometer control reg 1 - CTRL1 - 0x10 
        ### AND 
        ### Gyroscope control reg 2 - CTRL2 - 0x11 
        # The 4 MSBs will all be 0 as long as we only support high-perf mode
        mode = 0b0000 # NOTE ONLY SUPPORTING HIGH-PERF MODE CURRENTLY 
        ODR_bits = ODR_FROM_HZ[ODR_rate]
        self.bus.write_byte_data(self.TAD, 0x10, mode<<4 | ODR_bits)
        self.bus.write_byte_data(self.TAD, 0x11, mode<<4 | ODR_bits)

        ### Enable timestamp - FUNCTIONS_ENABLE - 0x50
        current = self.bus.read_byte_data(self.TAD, 0x50) 
        TIMESTAMP_EN = 1<<6 
        self.bus.write_byte_data(self.TAD, 0x50, current|TIMESTAMP_EN)

        ### Configuring pedometer and SFLP block for attitude
        ## Enable embedded functions registers in FUNC_CFG_ACCESS
        self.bus.write_byte_data(self.TAD, 0x01, 0x80)
        ## Enableing pedometer & SFLP block at EMB_FUNC_EN_A 
        current = self.bus.read_byte_data(self.TAD, 0x04)
        self.bus.write_byte_data(self.TAD, 0x04, current|(0b1010))
        # SFLP_ODR: match the accel/gyro ODR (capped at SFLP's 480Hz max). Bits 6, 1, 0 must be 1 (0x43)
        sflp_rate = min(ODR_rate, 480)
        if sflp_rate not in SFLP_ODR_FROM_HZ:
            raise ValueError(f"SFLP needs an ODR_rate of at least 15Hz, got {ODR_rate}")
        self.bus.write_byte_data(self.TAD, 0x5E, 0x43 | SFLP_ODR_FROM_HZ[sflp_rate]<<3)
        # Ensuring SFLP block is reinitialized (takes ~1.5s to get ready afterwards) 
        self.bus.write_byte_data(self.TAD, 0x66, 0b10) 
        ## Enableing MLC at EMB_FUNC_B for false positive detection
        # Don't care about the FSM or FIFO compression
        self.bus.write_byte_data(self.TAD, 0x05, 1<<4)
        ## Return to the main register bank (FUNC_CFG_ACCESS), else main registers are inaccessible
        self.bus.write_byte_data(self.TAD, 0x01, 0x00)
        ## Enableing false positive detection, FP_REJECTION_EN in PEDO_CMD_REG (0x83, advanced features page 1)
        self._write_advanced_page(1, 0x83, 1<<2)
        ### Configuring FIFO
        self.fifo_config(data_freq = ODR_rate) 
        print(f"CONFIG COMPLETE, TEMP READING: {self.get_temp()}") 

    def fifo_config(self, data_freq:int): 
        ### We'll reset the FIFO on init to ensure it starts back up, else it gets disabled after 1 read
        self.bus.write_byte_data(self.TAD, 0x0A, 0) # register CTRL4
        ### FIFO_CTRL1 - 0x07 
        ## 1 LSB = 7 bytes in the FIFO. Max capacity without compression is 1.5KB 
        ## NOTE currently setting it ~50% just as placeholder to give time to empty it before full. Can be tuned in future. 
        self.bus.write_byte_data(self.TAD, 0x07, 0x6B)
        ### FIFO_CTRL2 - 0x08 
        STOP_ON_WTM =      0b0<<7 # Limits the depth to the watermark, leaving this off as our WTM serves as warning 
        FIFO_COMPR_RT_EN = 0b0<<6 # Disable compression 
        ODR_CHG_EN =       0b0<<4 # Batch ODR CHANGE sensor in FIFO 
        UNCOMPR_RATE =    0b00<<1 # Configure compression algorithm 
        self.bus.write_byte_data(self.TAD, 0x08, STOP_ON_WTM|FIFO_COMPR_RT_EN|ODR_CHG_EN|UNCOMPR_RATE) # other bits must be 0 
        ### FIFO_CTRL3 - 0x09 
        ## Controls write frequency in FIFO for gyro and accel 
        ## keeping the same freq as the selected ODR 
        value = ODR_FROM_HZ[data_freq]<<4 | ODR_FROM_HZ[data_freq]
        self.bus.write_byte_data(self.TAD, 0x09, value)
        ### FIFO_CTRL4 - 0x0A 
        ## Controls timestamp, temperature, EIS batching and FIFO mode 
        DEC_TS_BATCH = 0b01<<6 # Batching timestamps, decimation 1 
        ODR_T_BATCH =  0b00<<4 # Not batching temp 
        G_EIS_FIFO_EN = 0b0<<3 # Not batching EIS 
        FIFO_MODE = 0b110      # Continuous mode (overwrites oldest data when full) 
        self.bus.write_byte_data(self.TAD, 0x0A, DEC_TS_BATCH|ODR_T_BATCH|G_EIS_FIFO_EN|FIFO_MODE)
        ### INT1_CTRL and INT2_CTRL - 0x0D and 0x0E 
        ## Can be used to enable interrupts on INT1 when FIFO full
        ## NOTE currently unused 
    
    def FIFO_past_WTM(self)->bool: 
        """Checks if the FIFO filling is equal to or greater than the set watermark"""
        return bool(self.bus.read_byte_data(self.TAD, 0x1C) & 0x80) # FIFO_STATUS2 register 

    def get_FIFO_count(self)->int: 
        """Returns the number of words in the FIFO"""
        ### Checking DIFF_FIFO which is split between FIFO_STATUS1 and FIFO_STATUS2 registers 
        ## It gives the number of words (1 word = 7 bytes) that are in FIFO 
        lo, st2 = self.bus.read_i2c_block_data(self.TAD, 0x1B, 2)  # STATUS1+STATUS2 together
        return min(((st2 & 0x01) << 8) | lo, self.fifo_capacity_words)

    def read_FIFO(self, apply_bias: bool = False, word_count: int | None = None) -> list[RawIMUSample]:
        """
        Reads all of the data present in the FIFO. 

        The FIFO can hold up to 256 words of uncompressed 6 byte data (1536bytes). A FIFO word is 7 bytes, but the 1 byte of TAG info is stored separately.
        
        Set **apply_bias** to False to NOT correct for bias (ex: if using GTSAM, the FG will apply the ConstantBias on it's end)
        
        RETURNS:
        - A list of tuples in the form [(timestamp, accel_data, gyro_data), ...]
            - accel_data is in mg's, gyro_data is in mdps and timestamp is in TICKS (32-bit based) 
            - Only complete timestamp/accel/gyro groups are returned. Incomplete
              groups are retained across reads or discarded when superseded.
        """
        samples: list[RawIMUSample] = []
        ### Checking how many words are in the FIFO 
        diff_FIFO = self.get_FIFO_count() if word_count is None else min(word_count, self.fifo_capacity_words)
        ### Reading FIFO_DATA_OUT_TAG and DATA registers (automatically wraps around with block read)
        residual_words = diff_FIFO 
        while residual_words>0: 
            n_words = min(4, residual_words) # read in chunks of 4 until we can't. read_i2c_block_data can read max of 32 bytes at a time
            FIFO_data = self.bus.read_i2c_block_data(self.TAD, 0x78, 7*n_words) 
            for i in range(n_words): 
                ## For each word in the data, determine what type it is and deconstruct it accordingly
                word = FIFO_data[i*7:(i+1)*7]
                tag_type =  word[0] >> 3       # 5 MSBs 
                tag_cnt  = (word[0]>>1) & 0b11 # Bits 1 and 2 
                if tag_type==0x00: # FIFO empty (can happen due to read timing differences), stop reading 
                    residual_words = 0 
                    break 

                # A TAG_CNT transition closes the previous temporal group. Drop
                # it when incomplete: RawIMUSample never exposes partial groups.
                if self._fifo_partial_tag_count is None:
                    self._fifo_partial_tag_count = tag_cnt
                    self._fifo_partial_sample = [None, None, None]
                elif tag_cnt != self._fifo_partial_tag_count:
                    self._fifo_partial_tag_count = tag_cnt
                    self._fifo_partial_sample = [None, None, None]

                X_data = (word[2]<<8) | word[1]
                Y_data = (word[4]<<8) | word[3]
                Z_data = (word[6]<<8) | word[5]
                sample = self._fifo_partial_sample
                if tag_type==0x01: # According to p.114 datasheet 
                    sample[2] = self.convert_gyro_bytes_to_mdps(X_data, Y_data, Z_data, apply_bias)
                elif tag_type==0x02: 
                    sample[1] = self.convert_accel_bytes_to_mgs(X_data, Y_data, Z_data, apply_bias)
                elif tag_type==0x04: 
                    sample[0] = X_data | (Y_data<<16) # Timestamp is just 4 bytes so we take the first 4
                else: 
                    print(f"unknown type in FIFO!: {hex(tag_type)}")

                # Complete groups can be returned now; only incomplete groups
                # need to survive until the next FIFO read.
                if sample[0] is not None and sample[1] is not None and sample[2] is not None:
                    samples.append((sample[0], sample[1], sample[2]))
                    self._fifo_partial_tag_count = None
                    self._fifo_partial_sample = None
            residual_words -= n_words 
        return samples

    def discard_FIFO(self) -> None:
        """Clear hardware FIFO contents and any partial group held by the parser."""
        self.read_FIFO(apply_bias=False)
        self._fifo_partial_tag_count = None
        self._fifo_partial_sample = None

    def get_temp(self): 
        """
        Reads the current temperature according to the 0x20 and 0x21 registers. 
        Result in degrees C.  
        """
        # The info is 2 bytes. Each stored in 0x20 and 0x21 respectively, with 0x20 being the lower one. 
        # read_word_data reads 2 bytes and treats the first one as the lower one, so no further rearranging needed. 
        raw = self.bus.read_word_data(self.TAD, 0x20) 
        return uint16_to_int16(raw) / 256 + 25 # Units based on p.16 of user manual 

    def get_pitch_roll_yaw_speeds(self, apply_bias=True)->np.ndarray: 
        """
        Gets the raw angular rate (in mdps) for the:
        - X (pitch) axis from the 0x22 and 0x23 registers. 
        - Y (roll)  axis from the 0x24 and 0x25 registers. 
        - Z (yaw)   axis from the 0x26 and 0x27 registers. 

        **The conversion units used depend on the selected gyro dps bandwidth.** 

        Set **apply_bias** to False to NOT correct for bias (ex: if using GTSAM, the FG will apply the ConstantBias on it's end)
        """
        data = self.bus.read_i2c_block_data(self.TAD, 0x22, 6)
        return self.convert_gyro_bytes_to_mdps(pitch = data[0] | (data[1] << 8),
                                               roll  = data[2] | (data[3] << 8),
                                               yaw   = data[4] | (data[5] << 8), apply_bias=apply_bias)

    def get_x_y_z_accel(self, apply_bias=True)->np.ndarray:
        """
        Gets the raw linear acceleration **(in mg)** for the:
        - X axis from the 0x28 and 0x29 registers. 
        - Y axis from the 0x2A and 0x2B registers. 
        - Z axis from the 0x2C and 0x2D registers. 

        **The conversion units used depend on the configured accelerometer scale.**   

        Set **apply_bias** to False to NOT correct for bias (ex: if using GTSAM, the FG will apply the ConstantBias on it's end)
        """
        data = self.bus.read_i2c_block_data(self.TAD, 0x28, 6)
        return self.convert_accel_bytes_to_mgs(x = data[0] | (data[1] << 8),
                                               y = data[2] | (data[3] << 8),
                                               z = data[4] | (data[5] << 8), apply_bias=apply_bias) 

    def get_timestamp(self, return_ticks=True)->int: 
        """
        Gets the timestamp data from the 0x40, 0x41, 0x42 and 0x43 registers. 
        Returns timestamp in 32-bit based ticks or in micro-seconds 
        """
        # From p.85, the conversion is 1LSB=21.7microseconds 
        raw_bytes = bytes(self.bus.read_i2c_block_data(self.TAD, 0x40, 4))
        return int.from_bytes(raw_bytes, 'little') if return_ticks else int.from_bytes(raw_bytes, 'little')*21.7

    def _write_advanced_page(self, page:int, address:int, value:int)->None:
        """
        Writes a register of an embedded advanced features page (write procedure p.156).
        Ends on the main register bank.
        """
        self.bus.write_byte_data(self.TAD, 0x01, 0x80) # FUNC_CFG_ACCESS: embedded functions bank
        try:
            self.bus.write_byte_data(self.TAD, 0x17, 1<<6)       # PAGE_RW: PAGE_WRITE = 1
            self.bus.write_byte_data(self.TAD, 0x02, page<<4 | 1) # PAGE_SEL (bit 0 must be 1)
            self.bus.write_byte_data(self.TAD, 0x08, address)    # PAGE_ADDRESS
            self.bus.write_byte_data(self.TAD, 0x09, value)      # PAGE_VALUE
            self.bus.write_byte_data(self.TAD, 0x17, 0x00)       # PAGE_RW: PAGE_WRITE = 0
            self.bus.write_byte_data(self.TAD, 0x02, 1)          # PAGE_SEL: back to page 0
        finally:
            self.bus.write_byte_data(self.TAD, 0x01, 0x00) # Back to main bank

    def set_step_debounce(self, steps:int)->None:
        """
        Sets the minimum number of steps before the step counter increments, PEDO_DEB_STEPS_CONF (0x84, advanced features page 1).
        Default is 10.
        """
        if not 0 <= steps <= 0xFF:
            raise ValueError(f"Step debounce must fit in a byte, got {steps}")
        self._write_advanced_page(1, 0x84, steps)

    def step_count(self)->int:
        """
        Current step count from STEP_COUNTER_L and STEP_COUNTER_H registers (embedded functions bank)
        Step count rolls over after 2^16
        """
        self.bus.write_byte_data(self.TAD, 0x01, 0x80) # FUNC_CFG_ACCESS: embedded functions bank
        try:
            data = self.bus.read_i2c_block_data(self.TAD, 0x62, 2)
        finally:
            self.bus.write_byte_data(self.TAD, 0x01, 0x00) # Back to main bank
        return data[0] | (data[1] << 8)

    def get_attitude(self)->tuple[float, float, float]:
        """
        Returns the current estimated attitude in degrees (yaw, pitch, roll) from the SFLP block (see p.8 datasheet)
        As of nov 20 2026, only planning to use static measure for initialization, FG tracks the rest. 
        - Static accuracy: 
            - Yaw: 0.5deg/5min 
            - Pitch & Roll: 1.5deg 
        -  Calibration time: 0.8s
        - Orientation stabilization time: 0.7s

        Game rotation vector (no magnetometer): yaw is relative to the SFLP (re)initialization heading.
        Angles follow the LSM6 convention (X=pitch ; Y=roll) 
        **NOT** the ZYX convention of gtsam.Rot3.Ypr (Y=pitch, X=roll),
        """
        # SFLP_QUATW_L (2Ah) to SFLP_QUATZ_H (31h), embedded functions bank, each a little-endian half-float (p.139)
        self.bus.write_byte_data(self.TAD, 0x01, 0x80) # FUNC_CFG_ACCESS: embedded functions bank
        try:
            data = self.bus.read_i2c_block_data(self.TAD, 0x2A, 8)
        finally:
            self.bus.write_byte_data(self.TAD, 0x01, 0x00) # Back to main bank
        w, x, y, z = np.frombuffer(bytes(data), dtype='<f2').astype(float)
        # Normalize: half-float precision and the lack of BDU on these registers leave a small norm error
        norm = np.sqrt(w*w + x*x + y*y + z*z)
        if norm == 0:
            raise RuntimeError("SFLP quaternion is zero, is SFLP_GAME_EN set and the gyro/accel running?")
        w, x, y, z = w/norm, x/norm, y/norm, z/norm
        yaw   = np.arctan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
        pitch  = np.arctan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
        roll = np.arcsin(np.clip(2*(w*y - z*x), -1.0, 1.0))
        return float(np.rad2deg(yaw)), float(np.rad2deg(pitch)), float(np.rad2deg(roll))
