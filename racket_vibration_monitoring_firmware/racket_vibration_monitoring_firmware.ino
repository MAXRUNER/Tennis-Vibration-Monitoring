
#ifndef RACKET_HOST_TEST
#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>


#endif
#include <math.h>
#include <stdint.h>
#include <string.h>

namespace study {
constexpr int Fs = 10000, N = 2048, Reference = 150, Sessions = 7;
constexpr float Spacing = float(Fs) / N;
constexpr int FirstBin = 1, LastBin = N/2;
constexpr unsigned SettleMs = 1500;
constexpr float DriftRate = 0.001f;
constexpr int NoiseSamples = 5 * Fs;
constexpr int AdcRailLow = 10, AdcRailHigh = 3740;
constexpr int MarginHz = 90;

constexpr int Calibration = 4096, MinCounts = 16, LockoutMs = 350;
constexpr int QuietSamples = Fs * 80 / 1000;
constexpr float Sigmas = 6.0f, Release = 0.60f;

constexpr bool CenterFrame = true;

struct Detector {
  float base, sigma;
  int threshold, low, quiet;
  bool armed;
  int minimum, maximum, lowRails, highRails;
  const char *problem() const {
    if(base<=AdcRailLow) return "A1 idle near ground";
    if(base>=AdcRailHigh) return "A1 idle near upper rail";
    if(lowRails || highRails) return "A1 clipped during calibration. Keep still and retry.";
    if(threshold>=1800) return "A1 unstable during calibration";
    return nullptr;
  }
  void calibrate(const int16_t *x) {
    minimum=maximum=x[0];
    lowRails=highRails=0;
    float m = 0, ss = 0;
    for(int i=0;i<Calibration;i++) {
      if(x[i]<minimum) minimum=x[i];
      if(x[i]>maximum) maximum=x[i];
      lowRails+=x[i]<=AdcRailLow;
      highRails+=x[i]>=AdcRailHigh;
      float d = x[i]-m;
      m += d/(i+1);
      ss += d*(x[i]-m);
    }
    base = m;
    sigma = sqrtf(ss/(Calibration-1));
    threshold = int(ceilf(Sigmas*sigma));
    if(threshold<MinCounts) threshold=MinCounts;
    low=int(floorf(threshold*Release));
    if(low<2) low=2;
    quiet=0;
    armed=true;
  }
  bool detect(int16_t sample, bool intervalPassed) {
    int d = int(sample)-int(lroundf(base));
    if(d<0) d=-d;
    if(!armed) {
      if(d<=low) {
        if(quiet<QuietSamples) ++quiet;
        if(quiet>=QuietSamples && intervalPassed) armed=true;
      } else quiet=0;
    } else if(intervalPassed && d>=threshold) {
      armed=false;
      quiet=0;
      return true;
    }
    if(d<low || (armed && d<threshold)) base += DriftRate*(sample-base);
    return false;
  }
};

struct Spectrum {
  float re[N], im[N], hann[N], wr[N/2], wi[N/2];
  void init() {
    const float tau=6.2831853071795864769f;
    for(int i=0;i<N;i++) hann[i]=0.5f*(1-cosf(tau*i/(N-1)));
    for(int i=0;i<N/2;i++) {
      wr[i]=cosf(tau*i/N);
      wi[i]=-sinf(tau*i/N);
    }
  }
  uint16_t peak(const int16_t *x) {
    int32_t sum=0;
    if(CenterFrame) for(int i=0;i<N;i++) sum+=x[i];
    return peakWithOffset(x,float(sum)/N);
  }
  uint16_t peakWithOffset(const int16_t *x,float mean) {
    for(int i=0,j=0;i<N;i++) {
      re[j]=(x[i]-mean)*hann[i];
      im[j]=0;
      int mask=N>>1;
      while(mask && (j&mask)) { j^=mask; mask>>=1; }
      j^=mask;
    }
    for(int span=2;span<=N;span*=2) {
      int half=span/2;
      for(int k=0;k<half;k++) {
        int t=k*(N/span);
        for(int a=k;a<N;a+=span) {
          int b=a+half;
          float r=wr[t]*re[b]-wi[t]*im[b];
          float v=wr[t]*im[b]+wi[t]*re[b];
          re[b]=re[a]-r; im[b]=im[a]-v;
          re[a]+=r; im[a]+=v;
        }
      }
    }
    float best=-1;
    uint16_t bin=FirstBin;
    for(int k=FirstBin;k<=LastBin;k++) {
      float power=re[k]*re[k]+im[k]*im[k];
      if(power>best) { best=power; bin=k; }
    }
    return bin;
  }
};

inline bool above(uint16_t bin, uint16_t mode, int margin=MarginHz) {
  return (int(bin)-int(mode))*Fs > margin*N;
}
struct Session {
  uint16_t count, mode, accepted, first[Reference];
  void add(uint16_t bin) {
    if(count<Reference) first[count]=bin;
    ++count;
    if(count==Reference) {
      int best=0;
      for(int i=0;i<Reference;i++) {
        int votes=0;
        for(int j=0;j<Reference;j++) votes+=first[j]==first[i];

        if(votes>best || (votes==best && first[i]<mode)) {
          best=votes; mode=first[i];
        }
      }
      accepted=0;
      for(int i=0;i<Reference;i++) accepted+=!above(first[i],mode);
    } else if(count>Reference && !above(bin,mode)) ++accepted;
  }
};
}


namespace study {
constexpr uint16_t Limit=2500;
static_assert(Limit<4096 && Sessions<8 && LastBin<2048,"packed field limits");
struct Entry {
  uint8_t data[6];
  uint8_t session() const { return data[0]&7; }
  uint16_t index() const { return data[1] | (uint16_t(data[2]&15)<<8); }
  uint16_t bin() const { return data[3] | (uint16_t(data[4]&7)<<8); }
  uint8_t check() const {
    uint8_t v=0x5a;
    for(int i=0;i<5;i++) {
      v^=data[i];
      for(int j=0;j<8;j++) v=uint8_t((v<<1)^((v&128)?7:0));
    }
    return v;
  }
  static Entry make(uint8_t s, uint16_t n=0, uint16_t k=0) {
    Entry e={{s,uint8_t(n),uint8_t(n>>8),uint8_t(k),uint8_t(k>>8),0}};
    e.data[5]=e.check();
    return e;
  }
};
static_assert(sizeof(Entry)==6,"record length");

struct Dataset {
  Session stats[Sessions+1];
  Entry rows[Limit];
  uint16_t total, controls;
  uint8_t active, latest;
  bool valid(const Entry &e) const {
    uint8_t s=e.session();
    if(e.data[5]!=e.check() || s>Sessions) return false;
    if((e.data[0]&248) || (e.data[2]&240) || (e.data[4]&248)) return false;
    if(e.index()==0) return e.bin()==0 && (!s || s>=latest);
    return total<Limit && s && s==active && e.index()==stats[s].count+1
      && e.bin()>=FirstBin && e.bin()<=LastBin;
  }
  bool add(const Entry &e) {
    if(!valid(e)) return false;
    if(e.index()==0) { active=e.session(); ++controls; }
    else {
      latest=e.session();
      rows[total++]=e;
      stats[latest].add(e.bin());
    }
    return true;
  }
};
}

#ifndef RACKET_HOST_TEST

#if !defined(ARDUINO_Seeed_XIAO_nRF52840_Sense) || !defined(NRF52840_XXAA)
#error Select Seeed XIAO nRF52840 Sense from Seeed nRF52 Boards (non-mbed).
#endif
namespace sampling {
constexpr unsigned Block=128, Slots=8;
constexpr uint32_t Routes=(1u<<4)|(1u<<5);
alignas(4) static int16_t dma[Slots][Block];
static volatile uint32_t ready;
static uint32_t consumed, lastRead;
static bool running;
static bool waitFor(volatile uint32_t &event) {
  uint32_t start=micros();
  while(!event) if(uint32_t(micros()-start)>10000) return false;
  return true;
}
static void stop() {
  NRF_TIMER4->TASKS_STOP=1;
  NRF_PPI->CHENCLR=Routes;
  NVIC_DisableIRQ(SAADC_IRQn);
  NRF_SAADC->INTENCLR=0xffffffffu;
  if(NRF_SAADC->ENABLE) {
    NRF_SAADC->EVENTS_STOPPED=0;
    NRF_SAADC->TASKS_STOP=1;
    waitFor(NRF_SAADC->EVENTS_STOPPED);
    NRF_SAADC->ENABLE=0;
  }
  running=false;
}
static bool crystalReady() {
  if(NRF_CLOCK->HFCLKSTAT & CLOCK_HFCLKSTAT_SRC_Msk) return true;
  NRF_CLOCK->TASKS_HFCLKSTART=1;
  uint32_t began=micros();
  while(!(NRF_CLOCK->HFCLKSTAT & CLOCK_HFCLKSTAT_SRC_Msk))
    if(uint32_t(micros()-began)>20000) return false;
  return true;
}
static bool start(bool midpoint=true) {
  if(!crystalReady()) return false;
  if(g_ADigitalPinMap[PIN_A1]!=3) return false;
  nrf_gpio_cfg_default(3);
  auto a=NRF_SAADC;
  auto t=NRF_TIMER4;
  a->ENABLE=SAADC_ENABLE_ENABLE_Enabled;
  a->RESOLUTION=SAADC_RESOLUTION_VAL_12bit;
  a->OVERSAMPLE=0;
  a->SAMPLERATE=0;
  for(int i=0;i<8;i++) { a->CH[i].PSELP=0; a->CH[i].PSELN=0; }
  a->CH[0].PSELP=SAADC_CH_PSELP_PSELP_AnalogInput1;

  uint32_t bias=midpoint ? SAADC_CH_CONFIG_RESP_VDD1_2 : SAADC_CH_CONFIG_RESP_Bypass;
  a->CH[0].CONFIG=(bias<<SAADC_CH_CONFIG_RESP_Pos)
    | (SAADC_CH_CONFIG_GAIN_Gain1_6<<SAADC_CH_CONFIG_GAIN_Pos)
    | (SAADC_CH_CONFIG_REFSEL_Internal<<SAADC_CH_CONFIG_REFSEL_Pos)
    | (SAADC_CH_CONFIG_TACQ_40us<<SAADC_CH_CONFIG_TACQ_Pos)
    | (SAADC_CH_CONFIG_MODE_SE<<SAADC_CH_CONFIG_MODE_Pos);
  t->TASKS_STOP=1; t->TASKS_CLEAR=1;
  t->MODE=TIMER_MODE_MODE_Timer;
  t->BITMODE=TIMER_BITMODE_BITMODE_32Bit;
  t->PRESCALER=0;
  t->CC[0]=16000000UL/study::Fs;
  t->SHORTS=TIMER_SHORTS_COMPARE0_CLEAR_Msk;
  t->EVENTS_COMPARE[0]=0;
  NRF_PPI->CH[4].EEP=uint32_t(&t->EVENTS_COMPARE[0]);
  NRF_PPI->CH[4].TEP=uint32_t(&a->TASKS_SAMPLE);
  NRF_PPI->CH[5].EEP=uint32_t(&a->EVENTS_END);
  NRF_PPI->CH[5].TEP=uint32_t(&a->TASKS_START);
  ready=0; consumed=0;
  a->EVENTS_END=0; a->EVENTS_STARTED=0;
  a->RESULT.MAXCNT=Block;
  a->RESULT.PTR=uint32_t(dma[0]);
  a->TASKS_START=1;
  if(!waitFor(a->EVENTS_STARTED)) { stop(); return false; }
  a->EVENTS_STARTED=0;
  a->RESULT.PTR=uint32_t(dma[1]);
  NVIC_ClearPendingIRQ(SAADC_IRQn);
  NVIC_SetPriority(SAADC_IRQn,3);
  a->INTENSET=SAADC_INTENSET_STARTED_Msk;
  NVIC_EnableIRQ(SAADC_IRQn);
  NRF_PPI->CHENSET=Routes;
  lastRead=millis();
  running=true;
  t->TASKS_START=1;
  return true;
}
static void onStart() {
  if(!NRF_SAADC->EVENTS_STARTED) return;
  NRF_SAADC->EVENTS_STARTED=0;
  NRF_SAADC->EVENTS_END=0;
  uint32_t next=ready+1;
  NRF_SAADC->RESULT.PTR=uint32_t(dma[(next+1)%Slots]);
  __DMB();
  ready=next;
  __DSB();
}
static int readBlock(int16_t *dst) {
  if(!crystalReady()) return -1;
  uint32_t pending=ready-consumed;
  if(pending>=Slots-1 || uint32_t(millis()-lastRead)>150) return -1;
  if(!pending) return 0;
  __DMB();
  memcpy(dst,dma[consumed%Slots],sizeof(dma[0]));
  __DMB();
  if(ready-consumed>=Slots-1) return -1;
  consumed++;
  lastRead=millis();
  return 1;
}
}
extern "C" void SAADC_IRQHandler(void) { sampling::onStart(); }

namespace storage {
static const char Path[]="/study.v1";
static study::Dataset db;
static bool mounted=false;
static bool mount() {
  mounted=InternalFS.Adafruit_LittleFS::begin();
  if(!mounted) {
    for(uint32_t addr=0xED000;addr<0xF4000;addr+=4)
      if(*reinterpret_cast<const volatile uint32_t*>(addr)!=0xffffffffu) return false;
    mounted=InternalFS.format() && InternalFS.Adafruit_LittleFS::begin();
  }
  return mounted;
}

static bool checkFlash() {
  const char *path="/rktcheck.tmp";
  auto fs=InternalFS._getFS();
  lfs_file_t file={};
  study::Entry out=study::Entry::make(7,150,1024), in={};
  if(lfs_file_open(fs,&file,path,LFS_O_WRONLY|LFS_O_CREAT|LFS_O_EXCL)<0) return false;
  bool ok=lfs_file_write(fs,&file,&out,sizeof(out))==int(sizeof(out));
  if(lfs_file_close(fs,&file)!=0) ok=false;
  if(ok && lfs_file_open(fs,&file,path,LFS_O_RDONLY)==0) {
    ok=lfs_file_read(fs,&file,&in,sizeof(in))==int(sizeof(in)) &&
       memcmp(&in,&out,sizeof(in))==0;
    if(lfs_file_close(fs,&file)!=0) ok=false;
  } else ok=false;
  return lfs_remove(fs,path)==0 && ok;
}
static bool load() {
  auto fs=InternalFS._getFS();
  lfs_file_t file={};
  int rc=lfs_file_open(fs,&file,Path,LFS_O_RDONLY);
  if(rc==LFS_ERR_NOENT) return true;
  if(rc<0) return false;
  bool ok=true;
  study::Entry e;
  for(;;) {
    int n=lfs_file_read(fs,&file,&e,sizeof(e));
    if(n==0) break;
    if(n!=int(sizeof(e)) || !db.add(e)) { ok=false; break; }
  }
  return lfs_file_close(fs,&file)==0 && ok;
}
static bool append(const study::Entry &e) {
  if(!mounted || !db.valid(e)) return false;
  auto fs=InternalFS._getFS();
  lfs_file_t file={};
  if(lfs_file_open(fs,&file,Path,LFS_O_WRONLY|LFS_O_CREAT|LFS_O_APPEND)<0) return false;
  bool ok=(lfs_file_size(fs,&file)==int((db.total+db.controls)*sizeof(e)));
  if(ok) ok=lfs_file_write(fs,&file,&e,sizeof(e))==int(sizeof(e));
  if(ok) ok=lfs_file_sync(fs,&file)==0;
  int closed=lfs_file_close(fs,&file);
  return ok && closed==0 && db.add(e);
}
}

#include <ctype.h>

namespace {
using namespace study;
using storage::db;
Spectrum spectrum;
Detector detector;
static_assert(Calibration>=N,"Calibration buffer must hold the FFT frame");
int16_t frame[Calibration], block[sampling::Block];
unsigned used=0;
bool waiting=false, bootWait=false, probe=false;
uint32_t armTime=0;
int secondsSeen=0;
uint32_t noiseStart=0;
bool noiseMode=false;
int noiseN=0, noiseMax=0, hitsAbove=0;
bool testMode=false, calibrated=false, stopping=false, hasHit=false;
uint32_t hitTime=0, startTime=0;
const char *fault=nullptr;
enum class Bench { Off, Original, Idle, Taps, DeviceOriginal, DeviceIdle };
Bench bench=Bench::Off;
Detector idleDetector;
int idleTriggers=0, lastIdleTrigger=0;
uint32_t tapStart=0;
unsigned taps=0, clipped=0;
constexpr unsigned PromptCount=5, PromptMs=3000;
unsigned prompt=0, byPrompt[PromptCount], promptPeak[PromptCount];
unsigned firstBinHits=0;
uint32_t previousTap=0;

void promptTap() {
  if(!Serial) return;
  Serial.print("TAP NOW "); Serial.print(prompt+1);
  Serial.print('/'); Serial.print(PromptCount);
  Serial.println(" - one gentle tap");
}

void reportBench() {
  if(!Serial) return;
  unsigned missed=0, extra=0;
  for(unsigned i=0;i<PromptCount;i++) {
    if(!byPrompt[i]) ++missed;
    else extra+=byPrompt[i]-1;
    Serial.print("PROMPT "); Serial.print(i+1);
    Serial.print(" detections="); Serial.print(byPrompt[i]);
    Serial.print(" peak_counts="); Serial.println(promptPeak[i]);
  }
  Serial.print("BENCH detected="); Serial.print(taps);
  Serial.print(" expected="); Serial.print(PromptCount);
  Serial.print(" empty_prompts="); Serial.print(missed);
  Serial.print(" extra_detections="); Serial.print(extra);
  Serial.print(" first_bin="); Serial.print(firstBinHits);
  Serial.print(" possible_clipping="); Serial.println(clipped);
}

void lights() {
  bool collecting=sampling::running && calibrated;
  bool target=collecting && !testMode && db.active && db.stats[db.active].accepted>=Reference;
  digitalWrite(LED_RED, fault ? LOW:HIGH);
  digitalWrite(LED_GREEN, collecting && !testMode ? LOW:HIGH);
  digitalWrite(LED_BLUE, !fault && (waiting || testMode || target || (sampling::running && !calibrated)) ? LOW:HIGH);
}
void fail(const char *reason) {
  sampling::stop();
  bench=Bench::Off;
  fault=reason;
  lights();
  if(Serial) { Serial.print("ERROR "); Serial.println(reason); }
}
void printHz(uint16_t k) {
  uint32_t num=uint32_t(k)*625;
  Serial.print(num/128); Serial.print('.');
  uint32_t fraction=(num%128)*78125UL;
  for(uint32_t p=1000000;p;p/=10) Serial.write(char('0'+(fraction/p)%10));
}
bool calibrationFault=false;
int diagWindow=0;
void reportInput() {
  Serial.print("A1 min="); Serial.print(detector.minimum);
  Serial.print(" mean="); Serial.print(detector.base,1);
  Serial.print(" max="); Serial.print(detector.maximum);
  Serial.print(" sigma="); Serial.print(detector.sigma,2);
  Serial.print(" low_samples="); Serial.print(detector.lowRails);
  Serial.print(" high_samples="); Serial.print(detector.highRails);
  Serial.print(" n="); Serial.println(Calibration);
}
void status() {
  Serial.println("RacketStudy 1.5");
  if(fault) { Serial.print("ERROR "); Serial.println(fault); }
  Serial.print("state=");
  Serial.print(waiting ? "armed" : !sampling::running ? "idle" : diagWindow ? "diag" : noiseMode ? "noise" : testMode ? "test" : "record");
  Serial.print(" persisted_session="); Serial.print(db.active);
  Serial.print(" total="); Serial.print(db.total);
  Serial.print(" cap="); Serial.println(Limit);
  if(calibrationFault) reportInput();
  if(calibrated) {
    Serial.print("idle_counts="); Serial.print(detector.base,1);
    Serial.print(" sigma="); Serial.print(detector.sigma,2);
    Serial.print(" trigger_counts="); Serial.print(detector.threshold);
    Serial.print(" rearm_counts="); Serial.println(detector.low);
  }
  for(int s=1;s<=Sessions;s++) {
    const auto &st=db.stats[s];
    if(!st.count && db.active!=s) continue;
    Serial.print("session="); Serial.print(s);
    Serial.print(" detected="); Serial.print(st.count);
    if(!st.mode) Serial.println(" baseline=pending");
    else {
      Serial.print(" mode_hz="); printHz(st.mode);
      Serial.print(" accepted="); Serial.print(st.accepted);
      Serial.print(" flagged="); Serial.println(st.count-st.accepted);
    }
  }
}
void dump(bool tagged) {
  if(fault) Serial.println("# WARNING incomplete or unverified log; exporting readable prefix");
  Serial.print("session,impact_count,frequency_hz");
  if(tagged) Serial.print(",cumulative_impact,baseline_hz,mishit_flag");
  Serial.println();
  for(unsigned i=0;i<db.total && Serial;i++) {
    const Entry &e=db.rows[i];
    Serial.print(e.session()); Serial.print(',');
    Serial.print(e.index()); Serial.print(',');
    printHz(e.bin());
    if(tagged) {
      Serial.print(','); Serial.print(i+1); Serial.print(',');
      uint16_t mode=db.stats[e.session()].mode;
      if(mode) {
        printHz(mode); Serial.print(','); Serial.print(above(e.bin(),mode)?1:0);
      } else Serial.print(",pending");
    }
    Serial.println();
  }

}
void beginRun(bool test, bool noise=false) {
  waiting=false;
  noiseMode=noise; secondsSeen=0;
  noiseN=noiseMax=hitsAbove=0;
  used=0; hasHit=false; calibrated=false; stopping=false; testMode=test;
  bool midpoint=bench!=Bench::Original && bench!=Bench::DeviceOriginal;
  if(!sampling::start(midpoint)) { fail("ADC startup"); return; }
  startTime=millis();
  lights();
}
void stopRun() {
  waiting=false;
  sampling::stop();
  bench=Bench::Off;
  diagWindow=0;
  stopping=false; used=0; testMode=false; noiseMode=false; probe=false;
  if(db.active && (!fault || calibrationFault) && !storage::append(Entry::make(0))) {
    calibrationFault=false;
    fail("STOP not saved. Reboot may resume."); return;
  }
  lights();
  if(Serial) { Serial.println("STOPPED"); status(); }
}

void reportTapSignal() {
  float baseline=detector.base;
  uint16_t idleBin=spectrum.peakWithOffset(frame,baseline);
  float shift=0, early=0, late=0;
  int lowSamples=0, highSamples=0, peakIndex=0;
  float peakDeviation=0;
  for(int i=0;i<N;i++) {
    float v=frame[i]-baseline;
    if(fabsf(v)>peakDeviation) {
      peakDeviation=fabsf(v);
      peakIndex=i;
    }
    lowSamples+=frame[i]<=AdcRailLow;
    highSamples+=frame[i]>=AdcRailHigh;
    shift+=v;
    if(i<N/4) early+=v*v;
    if(i>=3*N/4) late+=v*v;
  }
  Serial.print("  idle_ref_bin="); Serial.print(idleBin);
  Serial.print(" mean_shift_counts="); Serial.print(shift/N,2);
  Serial.print(" early_rms="); Serial.print(sqrtf(early/(N/4)),2);
  Serial.print(" late_rms="); Serial.println(sqrtf(late/(N/4)),2);
  Serial.print("  peak_after_trigger_ms="); Serial.print(1000.0f*peakIndex/Fs,1);
  Serial.print(" low_samples="); Serial.print(lowSamples);
  Serial.print(" high_samples="); Serial.println(highSamples);
}
void finishFrame() {
  sampling::stop();
  uint16_t k=spectrum.peak(frame);
  int lo=frame[0],hi=lo;
  for(int i=0;i<N;i++) { int v=frame[i]; if(v<lo) lo=v; if(v>hi) hi=v; }
  if(testMode) {
    if(bench==Bench::Taps) {
      ++taps;
      ++byPrompt[prompt];
      if(k==FirstBin) ++firstBinHits;
      if(lo<=AdcRailLow || hi>=AdcRailHigh) ++clipped;
      if(Serial) {
        Serial.print("prompt="); Serial.print(prompt+1);
        Serial.print(" delay_ms="); Serial.print(uint32_t(hitTime-tapStart));
        if(taps>1) {
          Serial.print(" gap_ms="); Serial.print(uint32_t(hitTime-previousTap));
        }
        Serial.print(' ');
      }
      previousTap=hitTime;
    }
    if(Serial) {
      Serial.print("TEST bin="); Serial.print(k);
      Serial.print(" raw_bin_hz="); printHz(k);
      Serial.print(" min_adc="); Serial.print(lo);
      Serial.print(" max_adc="); Serial.println(hi);
      if(bench==Bench::Taps) reportTapSignal();
      if(lo<=AdcRailLow || hi>=AdcRailHigh) Serial.println("A1 rail warning - possible clipping");
    }

    if(bench==Bench::Taps && clipped) {
      if(Serial) {
        Serial.print("BENCH ended early at prompt "); Serial.print(prompt+1);
        Serial.println(". Stop tapping and check A1 input range.");
      }
      stopRun();
      return;
    }
  } else {
    auto &st=db.stats[db.active];
    if(!storage::append(Entry::make(db.active,st.count+1,k))) {
      fail("write failed; check last row before reuse"); return;
    }
    if(Serial) {
      Serial.print("saved "); Serial.print(db.active); Serial.print(',');
      Serial.print(st.count); Serial.print(" raw_bin_hz="); printHz(k);
      if(st.mode) { Serial.print(" accepted="); Serial.print(st.accepted); }
      Serial.println();
    }
    if(db.total>=Limit) { stopRun(); fail("log full; export data"); return; }
  }
  used=0;
  if(stopping) { stopRun(); return; }
  if(!sampling::start()) { fail("ADC restart"); return; }
  lights();
}
void pump() {
  if(!sampling::running) return;
  int result=sampling::readBlock(block);
  if(result<0) { fail("ADC timeout or overrun; frame discarded"); return; }
  if(!result) return;
  uint32_t now=millis();

  if(bench==Bench::Taps && !used && uint32_t(now-tapStart)>=PromptMs) {
    if(prompt+1==PromptCount) {
      sampling::stop();
      reportBench();
      stopRun(); return;
    }
    ++prompt;
    tapStart=now;
    promptTap();
    return; 
  }
  if(!calibrated && uint32_t(now-startTime)<SettleMs) return;
  bool unlocked=!hasHit || uint32_t(now-hitTime)>=LockoutMs;
  for(int16_t x:block) {
    if(!calibrated) {
      frame[used++]=x;
      if(used==Calibration) {
        detector.calibrate(frame);
        if(bench==Bench::Original || bench==Bench::DeviceOriginal) {
          sampling::stop();
          if(Serial) { Serial.print("ORIGINAL "); reportInput(); }
          bench=bench==Bench::Original ? Bench::Idle : Bench::DeviceIdle;
          beginRun(true,true);
          return;
        }
        if((bench==Bench::Idle || bench==Bench::DeviceIdle) && Serial) {
          Serial.print("MIDPOINT "); reportInput();
        }
        if(diagWindow) {
          used=0;
          if(Serial) {
            Serial.print(diagWindow); Serial.print(" ");
            reportInput();
          }
          if(++diagWindow>20) { stopRun(); return; }
          continue;
        }
        if(const char *problem=detector.problem()) {
          calibrationFault=true;
          fail(problem);
          if(Serial) reportInput();
          return;
        }
        if(bench==Bench::DeviceIdle) {
          idleDetector=detector;
          idleTriggers=lastIdleTrigger=0;
        }
        used=0; calibrated=true; noiseStart=micros();
        lights();
        if(Serial) {
          Serial.print("READY idle_counts="); Serial.print(detector.base,1);
          Serial.print(" sigma="); Serial.print(detector.sigma,2);
          Serial.print(" trigger_counts="); Serial.println(detector.threshold);
        }
      }
      continue;
    }
    if(noiseMode) {

      if(bench==Bench::DeviceIdle) {
        int since=noiseN-lastIdleTrigger;
        if((!idleTriggers || since>=N) &&
           idleDetector.detect(x,!idleTriggers || since>=LockoutMs*Fs/1000)) {
          lastIdleTrigger=noiseN;
          ++idleTriggers;
        }
      }
      int d=abs(int(x)-int(lroundf(detector.base)));
      if(d>noiseMax) noiseMax=d;
      if(d>=detector.threshold) ++hitsAbove;
      if(++noiseN==(probe ? Fs : NoiseSamples)) {
        if(probe) {
          ++secondsSeen;
          if(Serial) {
            Serial.print("second="); Serial.print(secondsSeen);
            Serial.print(" peak_counts="); Serial.println(noiseMax);
          }
          noiseMax=noiseN=hitsAbove=0;
          if(secondsSeen==20) { stopRun(); return; }
          continue;
        }
        // Keep sampling across the quiet-to-tap transition so the input
        // does not lose its bias and produce a startup transient.
        uint32_t elapsed=micros()-noiseStart;
        bool timingOK=elapsed>=4950000 && elapsed<=5050000;
        if(Serial) {
          // Block delivery introduces up to 12.8 ms of timing uncertainty.
          Serial.print("NOISE elapsed_us="); Serial.print(elapsed);
          Serial.println(timingOK ? " timing=PASS" : " timing=CHECK");
          Serial.print("NOISE max_deviation_counts="); Serial.print(noiseMax);
          Serial.print(" samples_at_or_above_trigger="); Serial.println(hitsAbove);
        }
        if(bench==Bench::DeviceIdle && Serial) {
          Serial.print("DEVICE idle_triggers="); Serial.print(idleTriggers);
          Serial.println(timingOK && !idleTriggers && !hitsAbove ? " idle=PASS" : " idle=CHECK");
        }
        if(bench==Bench::Idle) {
          if(!timingOK || hitsAbove) {
            if(Serial) Serial.println("BENCH repeat while still. Check timing and noise.");
            stopRun(); return;
          }
          bench=Bench::Taps; noiseMode=false;
          taps=clipped=firstBinHits=prompt=0;
          memset(byPrompt,0,sizeof(byPrompt));
          memset(promptPeak,0,sizeof(promptPeak));
          tapStart=millis();
          promptTap();
          return;
        }
        stopRun(); return;
      }
      continue;
    }
    if(bench==Bench::Taps) {
      unsigned deviation=abs(int(x)-int(lroundf(detector.base)));
      if(deviation>promptPeak[prompt]) promptPeak[prompt]=deviation;
    }
    if(!used) {
      if(!detector.detect(x,unlocked)) continue;
      hasHit=true; hitTime=now;
    }
    frame[used++]=x;
    if(used==N) { finishFrame(); return; }
  }
}
bool checkFFT() {
  for(int i=0;i<N;i++) frame[i]=int16_t(1800+500*sinf(6.28318530718f*128*i/N));
  bool ok=spectrum.peak(frame)==128;
  Serial.println(ok ? "FFT 625 Hz PASS" : "FFT FAIL");
  return ok;
}
void command(const char *cmd) {
  if(!strcmp(cmd,"HELP")) {
    Serial.println("DEVICE | BENCH | DIAG | CHECK | NOISE | PROBE | TEST | ARM 1..7 | START 1..7 | STATUS | STOP | DUMP | TAGGED | RAW | HELP");
    Serial.println("Keep still through READY. Use STOP before export.");
  } else if(!strcmp(cmd,"STATUS")) status();
  else if(!strcmp(cmd,"STOP")) {
    if(sampling::running && calibrated && used) stopping=true;
    else stopRun();
  } else if(sampling::running || waiting) Serial.println("Send STOP first");
  else if(!strcmp(cmd,"RAW")) dump(false);
  else if(!strcmp(cmd,"DUMP")) dump(false);
  else if(!strcmp(cmd,"TAGGED")) dump(true);
  else if(!strcmp(cmd,"DEVICE") && db.active) Serial.println("Session active. Send STOP first.");
  else if(!db.active && (!fault || calibrationFault) &&
          (!strcmp(cmd,"DEVICE") || !strcmp(cmd,"BENCH") || !strcmp(cmd,"DIAG") || !strcmp(cmd,"NOISE"))) {
    fault=nullptr;
    calibrationFault=false;
    probe=false;
    if(!strcmp(cmd,"DEVICE")) {
      Serial.println("DEVICE keep still for nine seconds. No taps required.");
      if(!checkFFT()) { fail("FFT self-test failed"); return; }
      bench=Bench::DeviceOriginal;
    } else if(!strcmp(cmd,"BENCH")) {
      bench=Bench::Original;
      Serial.println("BENCH keep still for about nine seconds. Tap once per TAP NOW prompt.");
    }
    diagWindow=!strcmp(cmd,"DIAG") ? 1 : 0;
    beginRun(true,!diagWindow);
  } else if(fault) status();
  else if(!strcmp(cmd,"CHECK") && !db.active && !fault) {
    checkFFT();
    Serial.println(storage::checkFlash() ? "Flash PASS" : "Flash FAIL");
  } else if(!strcmp(cmd,"PROBE") && !db.active && !fault) {
    probe=true; beginRun(true,true);
  }
  else if(!strcmp(cmd,"TEST") && !db.active && !fault) beginRun(true);
  else if((!strncmp(cmd,"START ",6) && strlen(cmd)==7) || (!strncmp(cmd,"ARM ",4) && strlen(cmd)==5)) {
    char digit=cmd[strlen(cmd)-1];
    if(digit<'1' || digit>'7') { Serial.println("Session must be 1..7"); return; }
    uint8_t s=digit-'0';
    if(fault || db.total>=Limit || s<db.latest || (db.active && s!=db.active)) {
      Serial.println("Cannot start. Check STATUS and session order."); return;
    }
    if(s!=db.active && !storage::append(Entry::make(s))) { fail("session save failed"); return; }
    if(cmd[0]=='A') {
      waiting=true; bootWait=false; armTime=millis();
      lights();
      Serial.println("ARMED. Calibration in 10 seconds. Keep still until green.");
    } else beginRun(false);
  } else if(!strcmp(cmd,"DELETE RACKET LOG CONFIRMED") && storage::mounted && !db.active && !fault) {
    if(InternalFS.remove(storage::Path)) {
      memset(&db,0,sizeof(db));
      Serial.println("Racket log deleted");
    } else Serial.println("No deletion confirmed");
  } else Serial.println("Check STATUS or HELP. Use STOP before TEST.");
}
void console() {
  static char line[48];
  static unsigned len=0;
  static bool overflow=false;
  if(!Serial) return;
  for(unsigned i=0;i<64 && Serial.available();i++) {
    int c=Serial.read();
    if(c<0) break;
    if(c=='\r' || c=='\n') {
      line[len]=0;
      if(overflow) Serial.println("Line too long");
      else if(len) command(line);
      len=0; overflow=false;
    } else if(len+1<sizeof(line) && c>=32 && c<=126) line[len++]=char(toupper(c));
    else overflow=true;
  }
}
}

void recorderSetup() {
  pinMode(VBAT_ENABLE,OUTPUT); digitalWrite(VBAT_ENABLE,LOW);
  Serial.begin(115200);
  pinMode(LED_RED,OUTPUT); pinMode(LED_GREEN,OUTPUT); pinMode(LED_BLUE,OUTPUT);
  lights();
  spectrum.init();
  if(!storage::mount()) { fail("mount failed; nonblank flash preserved"); return; }
  if(!storage::load()) { fail("log read or integrity error"); return; }
  // J6 feeds the VBUS header. USB voltage alone cannot identify a host.
  if(db.active && db.total<Limit) {
    waiting=bootWait=true;
    armTime=millis();
    lights();
  }
}
void recorderLoop() {
  if(waiting && bootWait && TinyUSBDevice.mounted()) {
    waiting=false;
    lights(); // On USB reboot leave persisted session intact until STOP.
  }
  if(waiting && uint32_t(millis()-armTime)>=10000) beginRun(false);
  pump(); console(); delay(1);
}

void setup() { recorderSetup(); }
void loop() { recorderLoop(); }

#endif
