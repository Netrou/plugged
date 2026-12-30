#include <juce_audio_utils/juce_audio_utils.h>
#include <map>
#include "Dsp.h"
#include "Params.h"
using namespace juce;

struct Plugged : AudioProcessor {
    AudioProcessorValueTreeState state;
    std::map<String,std::atomic<float>*> raw;
    AutoTune tune; Env comp,gate,gateDet,ess; Biquad essHp,eq[3],geq[7]; Delay d1,d2; ::Reverb rev;
    double fs=44100; float gateGain=1;

    static AudioProcessorValueTreeState::ParameterLayout layout(){
        AudioProcessorValueTreeState::ParameterLayout l;
        for(auto&p:PARAMS){ float step=(String(p.id)=="key"||String(p.id)=="min")?1.f:0.001f;
            l.add(std::make_unique<AudioParameterFloat>(ParameterID{p.id,1},String(MODS[p.mod])+" "+p.name,NormalisableRange<float>(p.lo,p.hi,step),p.def)); }
        for(int m=0;m<9;++m) l.add(std::make_unique<AudioParameterBool>(ParameterID{"on"+String(m),1},String(MODS[m])+" ON",true));
        return l;
    }
    Plugged():AudioProcessor(BusesProperties().withInput("In",AudioChannelSet::stereo()).withOutput("Out",AudioChannelSet::stereo())),
        state(*this,nullptr,"plugged",layout()){
        for(auto&p:PARAMS) raw[p.id]=state.getRawParameterValue(p.id);
        for(int m=0;m<9;++m) raw["on"+String(m)]=state.getRawParameterValue("on"+String(m));
    }
    float g(const char*id){return raw[id]->load();}
    void prepareToPlay(double s,int)override{
        fs=s;tune.prepare(s);d1.prepare(s);d2.prepare(s);rev.prepare(s);
        comp=gate=gateDet=ess={};essHp={};for(auto&f:eq)f={};for(auto&f:geq)f={};gateGain=1;
    }
    void releaseResources()override{}
    bool isBusesLayoutSupported(const BusesLayout&b)const override{
        return b.getMainOutputChannelSet()==AudioChannelSet::stereo()&&b.getMainInputChannelSet()==AudioChannelSet::stereo();
    }
    void processBlock(AudioBuffer<float>&buf,MidiBuffer&)override{
        ScopedNoDenormals nd;
        double bpm=120; if(auto*ph=getPlayHead()) if(auto pos=ph->getPosition()) if(auto t=pos->getBpm()) bpm=*t;
        bool on[9]; for(int m=0;m<9;++m) on[m]=raw["on"+String(m)]->load()>0.5f;
        essHp.set(1,fs,g("sFrq")*0.6,0.707);
        eq[0].set(3,fs,200,0.707,g("eLo"));eq[1].set(2,fs,g("eSwp"),0.8,g("eMid"));eq[2].set(4,fs,4000,0.707,g("eHi"));
        const double freq[7]={100,200,400,800,1600,3200,6400}; const char*q[7]={"q1","q2","q3","q4","q5","q6","q7"};
        for(int i=0;i<7;++i) geq[i].set(2,fs,freq[i],1.4,g(q[i]));
        float amt=g("amt")/100,cThr=g("cThr"),cRat=g("cRat"),knee=jmax(0.01f,g("cKne"));
        int key=(int)g("key"); bool minor=g("min")>0.5f;
        float*L=buf.getWritePointer(0),*R=buf.getWritePointer(1);
        for(int n=0;n<buf.getNumSamples();++n){
            float s[2]={L[n],R[n]};
            if(on[0]){ // voix : correction en mono
                float y=tune.run(0.5f*(s[0]+s[1]),key,minor,amt); s[0]=s[1]=y; }
            if(on[1]){
                float lv=Decibels::gainToDecibels(comp.run(jmax(std::abs(s[0]),std::abs(s[1])),g("cAtk"),g("cRel"),fs),-100.f);
                float o=lv-cThr,gr=0;
                if(o>knee/2) gr=o*(1/cRat-1); else if(o>-knee/2) gr=(1/cRat-1)*(o+knee/2)*(o+knee/2)/(2*knee);
                for(auto&v:s) v*=db(gr); }
            if(on[2]){
                float lv=gateDet.run(jmax(std::abs(s[0]),std::abs(s[1])),1,50,fs);
                float t=lv>db(g("gThr"))?1.f:0.f;
                float c=std::exp(-1.f/(float)(0.001*(t>gateGain?g("gAtk"):g("gRel"))*fs));
                gateGain=t+c*(gateGain-t); for(auto&v:s) v*=gateGain; }
            if(on[3]){
                float h[2]={essHp.run(s[0],0),essHp.run(s[1],1)};
                float e=ess.run(jmax(std::abs(h[0]),std::abs(h[1])),1,60,fs),th=db(g("sThr"));
                float cut=e>th?1-th/e:0; for(int c=0;c<2;++c) s[c]-=h[c]*cut; }
            if(on[4]) for(int c=0;c<2;++c) for(auto&f:eq) s[c]=f.run(s[c],c);
            if(on[5]) d1.run(s,fs,g("dTim"),g("dFb")/100,g("dHp"),g("dLp"),g("dDry")/100,g("dWet")/100,0,db(g("dVol")));
            if(on[6]) for(int c=0;c<2;++c){ for(auto&f:geq) s[c]=f.run(s[c],c); s[c]*=db(g("qLv")); }
            if(on[7]) rev.run(s,g("rMix")/100,g("rSiz")/100,g("rTon")/100);
            if(on[8]) d2.run(s,fs,(float)(60000/bpm*g("pBt")),g("pFb")/100,g("pHp"),g("pLp"),g("pDry")/100,g("pWet")/100,g("pSpr")/100,db(g("pVol")));
            L[n]=s[0];R[n]=s[1];
        }
    }
    AudioProcessorEditor*createEditor()override;
    bool hasEditor()const override{return true;}
    const String getName()const override{return "Plugged VST";}
    bool acceptsMidi()const override{return false;}
    bool producesMidi()const override{return false;}
    double getTailLengthSeconds()const override{return 5;}
    int getNumPrograms()override{return 1;}
    int getCurrentProgram()override{return 0;}
    void setCurrentProgram(int)override{}
    const String getProgramName(int)override{return "BandLab";}
    void changeProgramName(int,const String&)override{}
    void getStateInformation(MemoryBlock&d)override{ if(auto x=state.copyState().createXml()) copyXmlToBinary(*x,d); }
    void setStateInformation(const void*d,int n)override{ if(auto x=getXmlFromBinary(d,n)) state.replaceState(ValueTree::fromXml(*x)); }
};

// Interface : une "tranche" par effet, chacune avec sa couleur de cable
struct Look : LookAndFeel_V4 {
    void drawRotarySlider(Graphics&g,int x,int y,int w,int h,float p,float a0,float a1,Slider&s)override{
        auto c=Point<float>(x+w*0.5f,y+h*0.5f); float r=jmin(w,h)*0.5f-3,a=a0+p*(a1-a0);
        Path bg,fg; bg.addCentredArc(c.x,c.y,r,r,0,a0,a1,true); fg.addCentredArc(c.x,c.y,r,r,0,a0,a,true);
        g.setColour(Colour(0xff3a3350)); g.strokePath(bg,PathStrokeType(3));
        g.setColour(s.findColour(Slider::rotarySliderFillColourId)); g.strokePath(fg,PathStrokeType(3));
        g.setColour(Colour(0xfff4f0ff)); g.fillEllipse(Rectangle<float>(r*1.4f,r*1.4f).withCentre(c));
        g.setColour(Colour(0xff171321)); g.drawLine({c,c.getPointOnCircumference(r*0.65f,a)},2.5f);
    }
};

struct Editor : AudioProcessorEditor {
    Look look; OwnedArray<Slider> knobs; OwnedArray<Label> names; OwnedArray<ToggleButton> power;
    OwnedArray<AudioProcessorValueTreeState::SliderAttachment> sa; OwnedArray<AudioProcessorValueTreeState::ButtonAttachment> ba;
    static Rectangle<int> cell(int m){return {12+(m%3)*356,70+(m/3)*222,344,210};}
    static Colour tint(int m){return Colour::fromHSV(std::fmod(0.75f+m*0.085f,1.f),0.55f,1.f,1.f);}
    Editor(Plugged&p):AudioProcessorEditor(p){
        setLookAndFeel(&look); int count[9]={};
        for(auto&d:PARAMS){
            auto*s=knobs.add(new Slider(Slider::RotaryHorizontalVerticalDrag,Slider::TextBoxBelow));
            s->setTextBoxStyle(Slider::TextBoxBelow,false,62,14);
            s->setColour(Slider::rotarySliderFillColourId,tint(d.mod));
            s->setColour(Slider::textBoxOutlineColourId,Colours::transparentBlack);
            addAndMakeVisible(s); sa.add(new AudioProcessorValueTreeState::SliderAttachment(p.state,d.id,*s));
            s->setNumDecimalPlacesToDisplay(1);
            auto*l=names.add(new Label({},d.name)); l->setJustificationType(Justification::centred);
            l->setFont(Font(FontOptions(12.f))); addAndMakeVisible(l);
            int i=count[d.mod]++; auto c=cell(d.mod);
            l->setBounds(c.getX()+4+(i%4)*84,c.getY()+34+(i/4)*86,84,14);
            s->setBounds(c.getX()+4+(i%4)*84,c.getY()+48+(i/4)*86,84,70);
        }
        for(int m=0;m<9;++m){ auto*b=power.add(new ToggleButton(MODS[m])); addAndMakeVisible(b);
            b->setColour(ToggleButton::tickColourId,tint(m)); b->setBounds(cell(m).reduced(8,6).removeFromTop(24));
            ba.add(new AudioProcessorValueTreeState::ButtonAttachment(p.state,"on"+String(m),*b)); }
        setSize(1080,740);
    }
    ~Editor()override{setLookAndFeel(nullptr);}
    void paint(Graphics&g)override{
        g.fillAll(Colour(0xff171321));
        g.setColour(Colour(0xfff4f0ff)); g.setFont(Font(FontOptions(36.f,Font::bold)));
        g.drawText("plugged",18,12,300,46,Justification::centredLeft);
        for(int m=0;m<9;++m){ g.setColour(Colour(0xff221c31)); g.fillRoundedRectangle(cell(m).toFloat(),10);
            g.setColour(tint(m)); g.fillRect(cell(m).getX()+12,cell(m).getY(),cell(m).getWidth()-24,3); }
    }
};
AudioProcessorEditor*Plugged::createEditor(){return new Editor(*this);}
AudioProcessor* JUCE_CALLTYPE createPluginFilter(){return new Plugged();}
