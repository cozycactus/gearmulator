#pragma once

#include "jucePluginEditorLib/pluginEditor.h"

namespace h3JucePlugin
{
	class Editor final : public jucePluginEditorLib::Editor
	{
	public:
		Editor(jucePluginEditorLib::Processor& _processor, const jucePluginEditorLib::Skin& _skin);

		std::pair<std::string, std::string> getDemoRestrictionText() const override;
	};
}
