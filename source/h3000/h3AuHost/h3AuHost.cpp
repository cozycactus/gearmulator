#include "JuceHeader.h"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <memory>

namespace
{
	juce::File defaultPluginFile()
	{
		return juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory)
			.getChildFile("Audio/Plug-Ins/Components/H3000.component");
	}

	juce::File demoFile()
	{
		return juce::File("/Users/ruslanmigirov/gearmulator/temp/h3000_audio/host_demo.wav");
	}

	bool writeDemoTone(const juce::File& file)
	{
		file.getParentDirectory().createDirectory();
		constexpr double sr = 44100.0;
		constexpr int n = 44100 * 4;
		juce::WavAudioFormat fmt;
		std::unique_ptr<juce::AudioFormatWriter> writer(
			fmt.createWriterFor(new juce::FileOutputStream(file), sr, 2, 16, {}, 0));
		if (!writer)
			return false;

		juce::AudioBuffer<float> buf(2, 512);
		for (int done = 0; done < n;)
		{
			const int block = juce::jmin(512, n - done);
			for (int i = 0; i < block; ++i)
			{
				const double t = static_cast<double>(done + i) / sr;
				const float env = 0.35f + 0.35f * static_cast<float>(std::sin(t * 2.0));
				const float s = env * static_cast<float>(std::sin(2.0 * juce::MathConstants<double>::pi * 440.0 * t));
				buf.setSample(0, i, s);
				buf.setSample(1, i, s * 0.85f);
			}
			writer->writeFromAudioSampleBuffer(buf, 0, block);
			done += block;
		}
		return true;
	}

	juce::PluginDescription findAu(juce::AudioPluginFormatManager& formats, const juce::File& file)
	{
		juce::PluginDescription desc;
		if (!file.exists())
			return desc;

		for (int i = 0; i < formats.getNumFormats(); ++i)
		{
			auto* format = formats.getFormat(i);
			if (!format)
				continue;

			juce::OwnedArray<juce::PluginDescription> types;
			juce::KnownPluginList list;
			list.scanAndAddFile(file.getFullPathName(), true, types, *format);
			const auto found = list.getTypes();
			if (!found.isEmpty())
				return found.getReference(0);
		}
		return desc;
	}

	float peakOf(const juce::AudioBuffer<float>& buffer, int numSamples)
	{
		float peak = 0.0f;
		for (int ch = 0; ch < buffer.getNumChannels(); ++ch)
			peak = juce::jmax(peak, buffer.getMagnitude(ch, 0, numSamples));
		return peak;
	}

	enum class SourceMode
	{
		file = 0,
		liveInput
	};

	bool looksLikeBluetoothName(const juce::String& name)
	{
		return name.containsIgnoreCase("AirPods")
			|| name.containsIgnoreCase("Bluetooth")
			|| name.containsIgnoreCase("Headset")
			|| name.containsIgnoreCase("Hands-Free");
	}

	class EngineCallback final : public juce::AudioIODeviceCallback
	{
	public:
		void setPlugin(juce::AudioPluginInstance* plugin) { m_plugin.store(plugin, std::memory_order_release); }
		void setBypass(bool bypass) { m_bypass.store(bypass, std::memory_order_release); }
		bool getBypass() const { return m_bypass.load(std::memory_order_acquire); }
		void setSourceMode(SourceMode mode) { m_mode.store(mode, std::memory_order_release); }
		SourceMode getSourceMode() const { return m_mode.load(std::memory_order_acquire); }
		void setLiveEnabled(bool enabled) { m_liveEnabled.store(enabled, std::memory_order_release); }
		bool isLiveEnabled() const { return m_liveEnabled.load(std::memory_order_acquire); }

		juce::AudioTransportSource& transport() { return m_transport; }

		std::atomic<float> inPeak{0.0f};
		std::atomic<float> outPeak{0.0f};
		std::atomic<uint64_t> callbacks{0};
		juce::String lastDeviceError;

		bool loadFile(juce::AudioFormatManager& formats, const juce::File& file, bool loop, juce::String& error)
		{
			std::unique_ptr<juce::AudioFormatReader> reader(formats.createReaderFor(file));
			if (!reader)
			{
				error = "Could not open " + file.getFileName();
				return false;
			}

			const auto sampleRate = reader->sampleRate;
			auto source = std::make_unique<juce::AudioFormatReaderSource>(reader.release(), true);
			source->setLooping(loop);

			{
				const juce::ScopedLock lock(m_lock);
				m_transport.stop();
				m_transport.setSource(nullptr);
				m_readerSource = std::move(source);
				m_hasFile = true;
				m_transport.setSource(m_readerSource.get(), 0, nullptr, sampleRate);
				m_readerSource->setLooping(loop);
			}
			return true;
		}

		void setLooping(bool loop)
		{
			const juce::ScopedLock lock(m_lock);
			if (m_readerSource)
				m_readerSource->setLooping(loop);
		}

		bool startFile()
		{
			const juce::ScopedLock lock(m_lock);
			if (!m_hasFile || m_readerSource == nullptr)
				return false;
			m_transport.setPosition(0.0);
			m_transport.start();
			return true;
		}

		void stopFile()
		{
			const juce::ScopedLock lock(m_lock);
			m_transport.stop();
		}

		bool isFilePlaying() const
		{
			const juce::ScopedLock lock(m_lock);
			return m_transport.isPlaying();
		}

		bool hasFile() const
		{
			const juce::ScopedLock lock(m_lock);
			return m_hasFile;
		}

		void preparePlugin(double sampleRate, int blockSize)
		{
			if (auto* plugin = m_plugin.load(std::memory_order_acquire))
			{
				plugin->enableAllBuses();
				juce::AudioProcessor::BusesLayout layout;
				layout.inputBuses.add(juce::AudioChannelSet::stereo());
				layout.outputBuses.add(juce::AudioChannelSet::stereo());
				plugin->setBusesLayout(layout);
				plugin->suspendProcessing(true);
				plugin->setRateAndBufferSizeDetails(sampleRate, blockSize);
				plugin->setPlayConfigDetails(2, 2, sampleRate, blockSize);
				plugin->prepareToPlay(sampleRate, blockSize);
				plugin->suspendProcessing(false);
			}
		}

		void audioDeviceAboutToStart(juce::AudioIODevice* device) override
		{
			const auto sr = device->getCurrentSampleRate();
			const auto bs = device->getCurrentBufferSizeSamples();
			{
				const juce::ScopedLock lock(m_lock);
				m_scratch.setSize(2, bs);
				m_transport.prepareToPlay(bs, sr);
			}
			preparePlugin(sr, bs);
		}

		void audioDeviceStopped() override
		{
			{
				const juce::ScopedLock lock(m_lock);
				m_transport.releaseResources();
			}
			if (auto* plugin = m_plugin.load(std::memory_order_acquire))
				plugin->releaseResources();
		}

		void audioDeviceError(const juce::String& errorMessage) override
		{
			lastDeviceError = errorMessage;
		}

		void audioDeviceIOCallbackWithContext(
			const float* const* inputChannelData,
			int numInputChannels,
			float* const* outputChannelData,
			int numOutputChannels,
			int numSamples,
			const juce::AudioIODeviceCallbackContext&) override
		{
			callbacks.fetch_add(1, std::memory_order_relaxed);

			for (int ch = 0; ch < numOutputChannels; ++ch)
			{
				if (outputChannelData[ch])
					juce::FloatVectorOperations::clear(outputChannelData[ch], numSamples);
			}

			{
				const juce::ScopedLock lock(m_lock);
				if (m_scratch.getNumSamples() < numSamples || m_scratch.getNumChannels() < 2)
					m_scratch.setSize(2, numSamples, false, false, true);
				m_scratch.clear();

				if (m_mode.load(std::memory_order_acquire) == SourceMode::liveInput)
				{
					// Live mic/line -> stereo scratch (only while monitoring).
					if (m_liveEnabled.load(std::memory_order_acquire)
						&& numInputChannels > 0 && inputChannelData != nullptr && inputChannelData[0] != nullptr)
					{
						juce::FloatVectorOperations::copy(m_scratch.getWritePointer(0), inputChannelData[0], numSamples);
						if (numInputChannels > 1 && inputChannelData[1] != nullptr)
							juce::FloatVectorOperations::copy(m_scratch.getWritePointer(1), inputChannelData[1], numSamples);
						else
							juce::FloatVectorOperations::copy(m_scratch.getWritePointer(1), inputChannelData[0], numSamples);
					}
				}
				else
				{
					juce::AudioSourceChannelInfo info(&m_scratch, 0, numSamples);
					m_transport.getNextAudioBlock(info);
					// Mono file -> stereo
					if (m_scratch.getMagnitude(1, 0, numSamples) < 1.0e-8f)
						m_scratch.copyFrom(1, 0, m_scratch, 0, 0, numSamples);
				}
			}

			inPeak.store(juce::jmax(inPeak.load(std::memory_order_relaxed) * 0.85f, peakOf(m_scratch, numSamples)),
				std::memory_order_relaxed);

			if (auto* plugin = m_plugin.load(std::memory_order_acquire))
			{
				if (!m_bypass.load(std::memory_order_acquire) && !plugin->isSuspended())
				{
					juce::MidiBuffer midi;
					juce::ScopedNoDenormals noDenormals;
					plugin->processBlock(m_scratch, midi);
				}
			}

			outPeak.store(juce::jmax(outPeak.load(std::memory_order_relaxed) * 0.85f, peakOf(m_scratch, numSamples)),
				std::memory_order_relaxed);

			const int copyCh = juce::jmin(numOutputChannels, m_scratch.getNumChannels());
			for (int ch = 0; ch < copyCh; ++ch)
			{
				if (outputChannelData[ch])
					juce::FloatVectorOperations::copy(outputChannelData[ch], m_scratch.getReadPointer(ch), numSamples);
			}
			for (int ch = copyCh; ch < numOutputChannels; ++ch)
			{
				if (outputChannelData[ch] && copyCh > 0)
					juce::FloatVectorOperations::copy(outputChannelData[ch], m_scratch.getReadPointer(0), numSamples);
			}
		}

	private:
		mutable juce::CriticalSection m_lock;
		juce::AudioTransportSource m_transport;
		std::unique_ptr<juce::AudioFormatReaderSource> m_readerSource;
		std::atomic<juce::AudioPluginInstance*> m_plugin{nullptr};
		std::atomic<bool> m_bypass{true};
		std::atomic<bool> m_liveEnabled{false};
		std::atomic<SourceMode> m_mode{SourceMode::file};
		juce::AudioBuffer<float> m_scratch;
		bool m_hasFile = false;
	};

	int runOfflineRender(const juce::StringArray& args)
	{
		const juce::File inFile = args.size() > 1 ? juce::File(args[1]) : demoFile();
		const juce::File outFile = args.size() > 2
			? juce::File(args[2])
			: juce::File("/Users/ruslanmigirov/gearmulator/temp/h3000_audio/host_live_render.wav");
		const bool bypass = args.contains("--bypass");

		juce::AudioPluginFormatManager formats;
		formats.addDefaultFormats();
		juce::AudioFormatManager audioFormats;
		audioFormats.registerBasicFormats();

		if (!inFile.existsAsFile())
			return 1;

		const auto desc = findAu(formats, defaultPluginFile());
		juce::String err;
		auto plugin = formats.createPluginInstance(desc, 44100.0, 512, err);
		if (!plugin)
			return 2;

		plugin->enableAllBuses();
		plugin->setPlayConfigDetails(2, 2, 44100.0, 512);
		plugin->prepareToPlay(44100.0, 512);

		std::unique_ptr<juce::AudioFormatReader> reader(audioFormats.createReaderFor(inFile));
		juce::WavAudioFormat wav;
		outFile.getParentDirectory().createDirectory();
		std::unique_ptr<juce::AudioFormatWriter> writer(
			wav.createWriterFor(new juce::FileOutputStream(outFile), reader->sampleRate, 2, 16, {}, 0));

		juce::AudioBuffer<float> buffer(2, 512);
		juce::MidiBuffer midi;
		float inPeak = 0, outPeak = 0;
		int64_t done = 0;
		while (done < reader->lengthInSamples)
		{
			const int n = static_cast<int>(juce::jmin<int64_t>(512, reader->lengthInSamples - done));
			buffer.clear();
			reader->read(&buffer, 0, n, done, true, true);
			if (reader->numChannels < 2)
				buffer.copyFrom(1, 0, buffer, 0, 0, n);
			inPeak = juce::jmax(inPeak, peakOf(buffer, n));
			if (!bypass)
				plugin->processBlock(buffer, midi);
			outPeak = juce::jmax(outPeak, peakOf(buffer, n));
			writer->writeFromAudioSampleBuffer(buffer, 0, n);
			done += n;
		}
		std::fprintf(stderr, "render in=%.3f out=%.3f -> %s\n", inPeak, outPeak, outFile.getFullPathName().toRawUTF8());
		return outPeak > 1.0e-6f ? 0 : 3;
	}

	class EditorWindow final : public juce::DocumentWindow
	{
	public:
		EditorWindow(const juce::String& name, juce::AudioProcessorEditor* editor)
			: DocumentWindow(name, juce::Colours::darkgrey, DocumentWindow::closeButton | DocumentWindow::minimiseButton)
		{
			setUsingNativeTitleBar(true);
			setContentOwned(editor, true);
			setResizable(true, false);
			centreWithSize(editor->getWidth(), editor->getHeight());
			setVisible(true);
		}
		void closeButtonPressed() override { setVisible(false); }
	};

	class MainComponent final : public juce::Component,
								private juce::Timer,
								private juce::ChangeListener,
								public juce::FileDragAndDropTarget
	{
	public:
		MainComponent()
		{
			setSize(720, 600);
			m_formats.addDefaultFormats();
			m_audioFormats.registerBasicFormats();

			m_status.setColour(juce::Label::textColourId, juce::Colour(0xfff4f0e6));
			addAndMakeVisible(m_status);
			m_meters.setColour(juce::Label::textColourId, juce::Colour(0xffb0a898));
			addAndMakeVisible(m_meters);

			m_sourceLabel.setText("Source", juce::dontSendNotification);
			m_sourceLabel.setColour(juce::Label::textColourId, juce::Colour(0xffc8c0b0));
			addAndMakeVisible(m_sourceLabel);

			addAndMakeVisible(m_sourceCombo);
			m_sourceCombo.addItem("File (WAV)", 1);
			m_sourceCombo.addItem("Microphone / Live Input", 2);
			m_sourceCombo.setSelectedId(1, juce::dontSendNotification);
			m_sourceCombo.onChange = [this] { onSourceChanged(); };

			addAndMakeVisible(m_openButton);
			m_openButton.onClick = [this] { openFile(); };
			addAndMakeVisible(m_playButton);
			m_playButton.onClick = [this] { play(); };
			addAndMakeVisible(m_stopButton);
			m_stopButton.onClick = [this] { stop(); };

			addAndMakeVisible(m_loopToggle);
			m_loopToggle.setToggleState(true, juce::dontSendNotification);
			m_loopToggle.onClick = [this] { m_engine.setLooping(m_loopToggle.getToggleState()); };

			addAndMakeVisible(m_bypassToggle);
			m_bypassToggle.setButtonText("Bypass FX");
			m_bypassToggle.setToggleState(true, juce::dontSendNotification);
			m_bypassToggle.onClick = [this] { m_engine.setBypass(m_bypassToggle.getToggleState()); };

			addAndMakeVisible(m_beepButton);
			m_beepButton.onClick = [this]
			{
				m_deviceManager.playTestSound();
				m_status.setText("Test beep on current output — if silent, change Output below", juce::dontSendNotification);
			};

			addAndMakeVisible(m_airpodsButton);
			m_airpodsButton.onClick = [this] { setupAirPodsForCurrentMode(); };

			addAndMakeVisible(m_editorButton);
			m_editorButton.onClick = [this] { showEditor(); };

			m_ioLabel.setText("Input / Output (AirPods: File=output only, Live=mic+phones)", juce::dontSendNotification);
			m_ioLabel.setColour(juce::Label::textColourId, juce::Colour(0xffc8c0b0));
			addAndMakeVisible(m_ioLabel);

			// Start with output only. Requesting 2 input ch breaks AirPods (1-ch mic)
			// and forces Bluetooth headset/SCO mode which often kills playback.
			m_deviceManager.initialise(0, 2, nullptr, true);
			m_deviceManager.addChangeListener(this);
			tuneDeviceSetupForMode(false);

			m_selector = std::make_unique<juce::AudioDeviceSelectorComponent>(
				m_deviceManager,
				0, 2,   // min/max input channels — 0 required for AirPods A2DP playback
				1, 2,   // min/max output channels
				false,
				false,
				true,
				false);
			addAndMakeVisible(*m_selector);

			if (!demoFile().existsAsFile())
				writeDemoTone(demoFile());

			m_engine.setBypass(true);
			m_engine.setSourceMode(SourceMode::file);
			m_deviceManager.addAudioCallback(&m_engine);

			if (!loadPlugin())
			{
				m_status.setText("Failed to load H3000 AU", juce::dontSendNotification);
			}
			else
			{
				juce::String err;
				if (m_engine.loadFile(m_audioFormats, demoFile(), true, err))
				{
					m_fileName = demoFile().getFileName();
					m_status.setText(deviceSummary() + " | File mode — Play, or switch Source to Microphone", juce::dontSendNotification);
				}
				else
				{
					m_status.setText(deviceSummary() + " | " + err, juce::dontSendNotification);
				}
			}

			startTimerHz(8);
		}

		~MainComponent() override
		{
			stopTimer();
			m_deviceManager.removeChangeListener(this);
			m_editorWindow.reset();
			m_deviceManager.removeAudioCallback(&m_engine);
			m_engine.setPlugin(nullptr);
			m_plugin.reset();
			m_selector.reset();
		}

		void paint(juce::Graphics& g) override
		{
			g.fillAll(juce::Colour(0xff14120f));
			g.setColour(juce::Colour(0xfff4f0e6));
			g.setFont(22.0f);
			g.drawText("H3000 AU Host", getLocalBounds().removeFromTop(36).reduced(12, 4), juce::Justification::centredLeft);
		}

		void resized() override
		{
			auto r = getLocalBounds().reduced(12);
			r.removeFromTop(40);
			m_status.setBounds(r.removeFromTop(36));
			m_meters.setBounds(r.removeFromTop(22));
			r.removeFromTop(6);

			auto srcRow = r.removeFromTop(28);
			m_sourceLabel.setBounds(srcRow.removeFromLeft(60));
			m_sourceCombo.setBounds(srcRow.removeFromLeft(220).reduced(2, 0));

			r.removeFromTop(6);
			auto row = r.removeFromTop(30);
			m_openButton.setBounds(row.removeFromLeft(70).reduced(2));
			m_playButton.setBounds(row.removeFromLeft(70).reduced(2));
			m_stopButton.setBounds(row.removeFromLeft(70).reduced(2));
			m_loopToggle.setBounds(row.removeFromLeft(70).reduced(2));
			m_bypassToggle.setBounds(row.removeFromLeft(100).reduced(2));
			m_beepButton.setBounds(row.removeFromLeft(90).reduced(2));
			m_airpodsButton.setBounds(row.removeFromLeft(100).reduced(2));
			m_editorButton.setBounds(row.removeFromLeft(90).reduced(2));

			r.removeFromTop(10);
			m_ioLabel.setBounds(r.removeFromTop(22));
			if (m_selector)
				m_selector->setBounds(r);
		}

		void changeListenerCallback(juce::ChangeBroadcaster*) override
		{
			if (m_tuningDevices)
				return;

			// Only auto-fix the known-broken case: File mode + Bluetooth with mic open
			// (that forces SCO and often silences AirPods output).
			if (m_engine.getSourceMode() == SourceMode::file)
			{
				juce::AudioDeviceManager::AudioDeviceSetup setup;
				m_deviceManager.getAudioDeviceSetup(setup);
				if (looksLikeBluetoothName(setup.outputDeviceName)
					&& setup.inputChannels.countNumberOfSetBits() > 0)
				{
					tuneDeviceSetupForMode(false);
					m_status.setText("AirPods: disabled mic input for File playback (keeps A2DP).",
						juce::dontSendNotification);
				}
			}

			if (m_engine.lastDeviceError.isNotEmpty())
			{
				m_status.setText("Device error: " + m_engine.lastDeviceError, juce::dontSendNotification);
				m_engine.lastDeviceError.clear();
			}
		}

		bool isInterestedInFileDrag(const juce::StringArray& files) override
		{
			for (const auto& f : files)
				if (juce::File(f).hasFileExtension("wav;aif;aiff;flac;mp3"))
					return true;
			return false;
		}

		void filesDropped(const juce::StringArray& files, int, int) override
		{
			for (const auto& p : files)
			{
				const juce::File f(p);
				if (!f.existsAsFile())
					continue;
				juce::String err;
				if (m_engine.loadFile(m_audioFormats, f, m_loopToggle.getToggleState(), err))
				{
					m_fileName = f.getFileName();
					m_sourceCombo.setSelectedId(1, juce::sendNotification);
					m_status.setText("Loaded " + m_fileName, juce::dontSendNotification);
					play();
					return;
				}
			}
		}

	private:
		juce::String findDeviceNameContaining(bool wantInput, const juce::StringArray& needles)
		{
			auto& types = m_deviceManager.getAvailableDeviceTypes();
			for (auto* type : types)
			{
				if (!type)
					continue;
				type->scanForDevices();
				const auto names = type->getDeviceNames(wantInput);
				for (const auto& name : names)
				{
					for (const auto& needle : needles)
						if (name.containsIgnoreCase(needle))
							return name;
				}
			}
			return {};
		}

		juce::String deviceSummary() const
		{
			juce::AudioDeviceManager::AudioDeviceSetup setup;
			m_deviceManager.getAudioDeviceSetup(setup);
			if (auto* d = m_deviceManager.getCurrentAudioDevice())
			{
				return "In " + juce::String(d->getActiveInputChannels().countNumberOfSetBits())
					+ "ch (" + (setup.inputDeviceName.isNotEmpty() ? setup.inputDeviceName : "-") + ")"
					+ "  Out " + juce::String(d->getActiveOutputChannels().countNumberOfSetBits())
					+ "ch (" + (setup.outputDeviceName.isNotEmpty() ? setup.outputDeviceName : d->getName()) + ")"
					+ "  @ " + juce::String(d->getCurrentSampleRate(), 0) + " Hz"
					+ " buf " + juce::String(d->getCurrentBufferSizeSamples());
			}
			return "No audio device";
		}

		// AirPods break when opened as duplex (mic+phones): macOS switches them to
		// SCO/headset profile. File playback must be output-only. Live mic needs 1 in ch.
		void tuneDeviceSetupForMode(bool live, bool forceBluetoothSampleRate = true)
		{
			if (m_tuningDevices)
				return;

			const juce::ScopedValueSetter<bool> scope(m_tuningDevices, true);

			juce::AudioDeviceManager::AudioDeviceSetup setup;
			m_deviceManager.getAudioDeviceSetup(setup);

			const bool btOut = looksLikeBluetoothName(setup.outputDeviceName);
			const bool btIn = looksLikeBluetoothName(setup.inputDeviceName);

			if (!live && (btOut || btIn))
			{
				// Playback path: disable inputs so A2DP stereo stays alive.
				setup.inputDeviceName.clear();
				setup.inputChannels.clear();
				setup.useDefaultInputChannels = false;
				if (forceBluetoothSampleRate)
				{
					setup.sampleRate = 48000.0;
					setup.bufferSize = juce::jmax(setup.bufferSize, 512);
				}
			}
			else if (live)
			{
				if (setup.inputChannels.countNumberOfSetBits() == 0)
					setup.inputChannels.setBit(0); // mono mics (AirPods/iPhone/MacBook)
				// Never request >1 input on BT headsets.
				if (btIn || btOut)
				{
					setup.inputChannels.clear();
					setup.inputChannels.setBit(0);
				}
				setup.useDefaultInputChannels = false;

				// Keep BT input/output on the same product when possible.
				if (btOut && (setup.inputDeviceName.isEmpty() || !looksLikeBluetoothName(setup.inputDeviceName)))
					setup.inputDeviceName = setup.outputDeviceName;
				if (btIn && setup.outputDeviceName.isEmpty())
					setup.outputDeviceName = setup.inputDeviceName;

				if (btIn || btOut)
					setup.bufferSize = juce::jmax(setup.bufferSize, 1024);
			}

			if (setup.outputChannels.countNumberOfSetBits() == 0)
				setup.outputChannels.setRange(0, 2, true);
			setup.useDefaultOutputChannels = false;

			const auto err = m_deviceManager.setAudioDeviceSetup(setup, true);
			if (err.isNotEmpty())
				m_status.setText("Audio setup: " + err, juce::dontSendNotification);
		}

		void setupAirPodsForCurrentMode()
		{
			const juce::ScopedValueSetter<bool> scope(m_tuningDevices, true);

			const auto outName = findDeviceNameContaining(false, {"AirPods"});
			const auto inName = findDeviceNameContaining(true, {"AirPods"});
			if (outName.isEmpty() && inName.isEmpty())
			{
				m_status.setText("AirPods not found — connect them in macOS, then click again", juce::dontSendNotification);
				return;
			}

			const bool live = m_sourceCombo.getSelectedId() == 2;
			juce::AudioDeviceManager::AudioDeviceSetup setup;
			m_deviceManager.getAudioDeviceSetup(setup);
			setup.outputDeviceName = outName.isNotEmpty() ? outName : inName;
			setup.outputChannels.clear();
			setup.outputChannels.setRange(0, 2, true);
			setup.useDefaultOutputChannels = false;

			if (live)
			{
				setup.inputDeviceName = inName.isNotEmpty() ? inName : outName;
				setup.inputChannels.clear();
				setup.inputChannels.setBit(0);
				setup.useDefaultInputChannels = false;
				setup.bufferSize = 1024;
				m_status.setText("AirPods live: mic+phones (headset/SCO). Expect lower quality. Monitor.",
					juce::dontSendNotification);
			}
			else
			{
				// Critical: no input device, or A2DP dies / opens as silent SCO.
				setup.inputDeviceName.clear();
				setup.inputChannels.clear();
				setup.useDefaultInputChannels = false;
				setup.sampleRate = 48000.0;
				setup.bufferSize = 512;
				m_status.setText("AirPods file: output-only @ 48 kHz. Press Play / Test Beep.",
					juce::dontSendNotification);
			}

			const auto err = m_deviceManager.setAudioDeviceSetup(setup, true);
			if (err.isNotEmpty())
				m_status.setText("AirPods setup failed: " + err + " — reconnect AirPods in Control Center", juce::dontSendNotification);
			else if (m_deviceManager.getCurrentAudioDevice() == nullptr)
				m_status.setText("AirPods selected but device failed to open", juce::dontSendNotification);
		}

		void onSourceChanged()
		{
			const bool live = m_sourceCombo.getSelectedId() == 2;
			m_engine.setSourceMode(live ? SourceMode::liveInput : SourceMode::file);
			m_engine.stopFile();
			m_engine.setLiveEnabled(false);
			m_liveMonitoring = false;

			m_openButton.setEnabled(!live);
			m_loopToggle.setEnabled(!live);
			m_playButton.setButtonText(live ? "Monitor" : "Play");

			tuneDeviceSetupForMode(live);

			if (live)
			{
				m_status.setText("Live mic mode. For AirPods use button «AirPods». Then Monitor.",
					juce::dontSendNotification);
			}
			else
			{
				m_status.setText("File mode. For AirPods click «AirPods» (output-only), then Play.",
					juce::dontSendNotification);
			}
		}

		bool loadPlugin()
		{
			const auto desc = findAu(m_formats, defaultPluginFile());
			if (desc.fileOrIdentifier.isEmpty())
				return false;

			juce::String error;
			m_deviceManager.removeAudioCallback(&m_engine);
			auto instance = m_formats.createPluginInstance(desc, 44100.0, 512, error);
			if (!instance)
			{
				m_deviceManager.addAudioCallback(&m_engine);
				m_status.setText("Load error: " + error, juce::dontSendNotification);
				return false;
			}

			m_editorWindow.reset();
			m_engine.setPlugin(nullptr);
			m_plugin = std::move(instance);
			m_engine.setPlugin(m_plugin.get());
			if (auto* d = m_deviceManager.getCurrentAudioDevice())
				m_engine.audioDeviceAboutToStart(d);
			m_deviceManager.addAudioCallback(&m_engine);
			showEditor();
			return true;
		}

		void openFile()
		{
			m_chooser = std::make_unique<juce::FileChooser>("Open audio", demoFile().getParentDirectory(),
				m_audioFormats.getWildcardForAllFormats());
			m_chooser->launchAsync(juce::FileBrowserComponent::openMode | juce::FileBrowserComponent::canSelectFiles,
				[this](const juce::FileChooser& fc)
				{
					const auto f = fc.getResult();
					if (!f.existsAsFile())
						return;
					juce::String err;
					if (m_engine.loadFile(m_audioFormats, f, m_loopToggle.getToggleState(), err))
					{
						m_fileName = f.getFileName();
						m_sourceCombo.setSelectedId(1, juce::dontSendNotification);
						m_engine.setSourceMode(SourceMode::file);
						m_status.setText("Loaded " + m_fileName + " — press Play", juce::dontSendNotification);
					}
					else
					{
						m_status.setText(err, juce::dontSendNotification);
					}
				});
		}

		void play()
		{
			if (!m_plugin)
			{
				m_status.setText("No plugin", juce::dontSendNotification);
				return;
			}
			if (!m_deviceManager.getCurrentAudioDevice())
			{
				m_status.setText("No audio device — choose Input/Output below", juce::dontSendNotification);
				return;
			}

			m_engine.setBypass(m_bypassToggle.getToggleState());

			// Re-assert BT-safe routing right before starting audio.
			tuneDeviceSetupForMode(m_engine.getSourceMode() == SourceMode::liveInput);

			if (m_deviceManager.getCurrentAudioDevice() == nullptr)
			{
				m_status.setText("Device failed to open — try AirPods button or MacBook Speakers", juce::dontSendNotification);
				return;
			}

			if (m_engine.getSourceMode() == SourceMode::liveInput)
			{
				auto* d = m_deviceManager.getCurrentAudioDevice();
				const int ins = d ? d->getActiveInputChannels().countNumberOfSetBits() : 0;
				if (ins <= 0)
				{
					m_status.setText("No input channels — enable mic below, or click AirPods in Live mode", juce::dontSendNotification);
					return;
				}
				m_liveMonitoring = true;
				m_engine.setLiveEnabled(true);
				m_status.setText("Monitoring live (" + juce::String(ins) + " ch) | " + deviceSummary()
					+ (m_engine.getBypass() ? " [BYPASS]" : " [FX]"),
					juce::dontSendNotification);
				return;
			}

			if (!m_engine.hasFile())
			{
				m_status.setText("Open a WAV first", juce::dontSendNotification);
				openFile();
				return;
			}

			m_liveMonitoring = false;
			m_engine.setLooping(m_loopToggle.getToggleState());
			if (!m_engine.startFile())
			{
				m_status.setText("Play failed", juce::dontSendNotification);
				return;
			}
			m_status.setText("Playing " + m_fileName + " | " + deviceSummary()
				+ (m_engine.getBypass() ? " [BYPASS]" : " [FX]"),
				juce::dontSendNotification);
		}

		void stop()
		{
			m_liveMonitoring = false;
			m_engine.setLiveEnabled(false);
			m_engine.stopFile();
			m_status.setText("Stopped", juce::dontSendNotification);
		}

		void showEditor()
		{
			if (!m_plugin)
				return;
			if (m_editorWindow && m_editorWindow->isVisible())
			{
				m_editorWindow->toFront(true);
				return;
			}
			if (auto* ed = m_plugin->createEditor())
				m_editorWindow = std::make_unique<EditorWindow>("H3000", ed);
		}

		void timerCallback() override
		{
			const bool live = m_engine.getSourceMode() == SourceMode::liveInput;
			if (live)
				m_playButton.setButtonText(m_liveMonitoring ? "Live" : "Monitor");
			else
				m_playButton.setButtonText(m_engine.isFilePlaying() ? "Playing" : "Play");

			juce::String inName = "-";
			juce::String outName = "-";
			if (auto* d = m_deviceManager.getCurrentAudioDevice())
			{
				outName = d->getName();
				// Input device name is in the setup (device may be duplex).
			}
			juce::AudioDeviceManager::AudioDeviceSetup setup;
			m_deviceManager.getAudioDeviceSetup(setup);
			inName = setup.inputDeviceName.isNotEmpty() ? setup.inputDeviceName : "(default in)";

			m_meters.setText(
				"mic/in " + juce::String(m_engine.inPeak.load(), 3)
				+ "   out " + juce::String(m_engine.outPeak.load(), 3)
				+ "   cb " + juce::String(static_cast<juce::int64>(m_engine.callbacks.load()))
				+ "   |  " + inName + " → " + outName,
				juce::dontSendNotification);
		}

		juce::AudioPluginFormatManager m_formats;
		juce::AudioFormatManager m_audioFormats;
		juce::AudioDeviceManager m_deviceManager;
		EngineCallback m_engine;
		std::unique_ptr<juce::AudioPluginInstance> m_plugin;
		std::unique_ptr<EditorWindow> m_editorWindow;
		std::unique_ptr<juce::FileChooser> m_chooser;
		std::unique_ptr<juce::AudioDeviceSelectorComponent> m_selector;

		juce::Label m_status, m_meters, m_sourceLabel, m_ioLabel;
		juce::ComboBox m_sourceCombo;
		juce::TextButton m_openButton{"Open"};
		juce::TextButton m_playButton{"Play"};
		juce::TextButton m_stopButton{"Stop"};
		juce::ToggleButton m_loopToggle{"Loop"};
		juce::ToggleButton m_bypassToggle;
		juce::TextButton m_beepButton{"Test Beep"};
		juce::TextButton m_airpodsButton{"AirPods"};
		juce::TextButton m_editorButton{"Plugin UI"};
		juce::String m_fileName;
		bool m_liveMonitoring = false;
		bool m_tuningDevices = false;
	};

	class MainWindow final : public juce::DocumentWindow
	{
	public:
		MainWindow()
			: DocumentWindow("h3AuHost",
				juce::Desktop::getInstance().getDefaultLookAndFeel().findColour(ResizableWindow::backgroundColourId),
				DocumentWindow::allButtons)
		{
			setUsingNativeTitleBar(true);
			setContentOwned(new MainComponent(), true);
			setResizable(true, false);
			centreWithSize(720, 600);
			setVisible(true);
		}
		void closeButtonPressed() override { juce::JUCEApplication::getInstance()->systemRequestedQuit(); }
	};

	class App final : public juce::JUCEApplication
	{
	public:
		const juce::String getApplicationName() override { return "h3AuHost"; }
		const juce::String getApplicationVersion() override { return "0.4"; }
		bool moreThanOneInstanceAllowed() override { return true; }

		void initialise(const juce::String& commandLine) override
		{
			juce::StringArray args;
			args.addTokens(commandLine, true);
			if (args.contains("--render") || args.contains("--diagnose"))
			{
				if (!demoFile().existsAsFile())
					writeDemoTone(demoFile());
				juce::StringArray renderArgs{"h3AuHost"};
				for (const auto& a : args)
					if (a != "--render" && a != "--diagnose")
						renderArgs.add(a);
				setApplicationReturnValue(runOfflineRender(renderArgs));
				quit();
				return;
			}
			m_window = std::make_unique<MainWindow>();
		}

		void shutdown() override { m_window.reset(); }

	private:
		std::unique_ptr<MainWindow> m_window;
	};
}

START_JUCE_APPLICATION(App)
