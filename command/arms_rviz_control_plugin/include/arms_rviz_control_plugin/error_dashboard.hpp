#pragma once
#include "arms_rviz_control_plugin/error_sparkline.hpp"
#include <memory>
#include <Overlay/OgreOverlay.h>
#include <Overlay/OgreOverlayManager.h>
#include <Overlay/OgreOverlayContainer.h>
#include <Overlay/OgreTextAreaOverlayElement.h>
#include <Overlay/OgreBorderPanelOverlayElement.h>
#include <Overlay/OgreFontManager.h>
#include <OgreMaterialManager.h>
#include <OgreTechnique.h>
#include <OgrePass.h>
#include <OgreTextureUnitState.h>
#include <QString>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <vector>

namespace arms_rviz_control_plugin {
class ErrorDashboard {
public:
    static constexpr size_t kRowCount = 5;

    ErrorDashboard() {
        static std::atomic<unsigned> next_id{0};
        name_ = "TrackingErrorHUD/" + std::to_string(next_id++);
        font_ = Ogre::FontManager::getSingleton().create(name_+"/font", Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);
        font_->setType(Ogre::FT_TRUETYPE);
        font_->setSource("LiberationSans-Bold.ttf");
        font_->setTrueTypeSize(80);
        font_->setTrueTypeResolution(192);
        font_->load();
        createMaterial("border", Ogre::ColourValue(0.43, 0.49, 0.57, 1));
        auto& manager = Ogre::OverlayManager::getSingleton();
        overlay_ = manager.create(name_);
        overlay_->setZOrder(500);
        panel_ = static_cast<Ogre::OverlayContainer*>(manager.createOverlayElement("Panel", name_+"/panel"));
        panel_->setMetricsMode(Ogre::GMM_PIXELS);
        panel_->setHorizontalAlignment(Ogre::GHA_RIGHT);
        overlay_->add2D(panel_);

        mpc_card_ = static_cast<Ogre::BorderPanelOverlayElement*>(manager.createOverlayElement(
            "BorderPanel", name_+"/mpc_card"));
        mpc_card_->setMetricsMode(Ogre::GMM_PIXELS);
        mpc_card_->setBorderMaterialName(name_+"/border");
        panel_->addChild(mpc_card_);
        text_parent_ = mpc_card_;
        mpc_title_ = addText("MPC", 12, 8, 24, Ogre::ColourValue::Black);
        mpc_chart_ = std::make_unique<ErrorSparkline>(name_+"/mpc_chart", mpc_card_, 12);
        mpc_value_ = addText("--", 12, 38, 46, muted());
        mpc_unit_ = addText("MPC (ms)", 12, 86, 20, Ogre::ColourValue::Black);
        mpc_status_ = addText("Waiting for timing", 12, 112, 16, Ogre::ColourValue::Black);

        const char* names[kRowCount] = {"ARM", "RIGHT ARM", "BODY", "HEAD", "BASE"};
        for (size_t row = 0; row < kRowCount; ++row) {
            auto* card = static_cast<Ogre::BorderPanelOverlayElement*>(manager.createOverlayElement(
                "BorderPanel", name_+"/card"+std::to_string(row)));
            card->setMetricsMode(Ogre::GMM_PIXELS);
            card->setBorderMaterialName(name_+"/border");
            panel_->addChild(card);
            cards_[row] = card;
            card->hide();
            text_parent_ = card;
            titles_[row] = addText(names[row], 12, 8, 24, Ogre::ColourValue::Black);
            for (size_t col = 0; col < 2; ++col) {
                charts_[row][col] = std::make_unique<ErrorSparkline>(name_+"/chart"+std::to_string(row*2+col), card, 12+col*174);
                values_[row][col] = addText("--", 12+col*174, 38, 46, muted());
                const char* unit = (col == 0) ? "POS (mm)" : (row == 4 ? "YAW (deg)" : "ANG (deg)");
                units_[row][col] = addText(unit, 12+col*174, 86, 20, Ogre::ColourValue::Black);
            }
            status_[row] = addText("Waiting for poses", 12, 112, 16, Ogre::ColourValue::Black);
        }
        applyLayout();
    }
    ~ErrorDashboard() {
        auto& manager = Ogre::OverlayManager::getSingleton();
        overlay_->hide();
        mpc_chart_.reset();
        for (auto& row : charts_) for (auto& chart : row) chart.reset();
        for (auto* text : texts_) {
            text->getParent()->removeChild(text->getName());
            manager.destroyOverlayElement(text);
        }
        for (auto* card : cards_) {
            panel_->removeChild(card->getName());
            manager.destroyOverlayElement(card);
        }
        panel_->removeChild(mpc_card_->getName());
        manager.destroyOverlayElement(mpc_card_);
        overlay_->remove2D(panel_);
        manager.destroyOverlayElement(panel_);
        manager.destroy(overlay_);
        for (const auto& material : materials_) Ogre::MaterialManager::getSingleton().remove(material->getName());
        Ogre::FontManager::getSingleton().remove(font_->getName());
    }
    ErrorDashboard(const ErrorDashboard&) = delete;
    ErrorDashboard& operator=(const ErrorDashboard&) = delete;
    void setActive(const std::array<bool, kRowCount>& active) {
        if (active == active_) return;
        for (size_t row = 0; row < cards_.size(); ++row) {
            if (active[row] != active_[row]) {
                for (auto& chart : charts_[row]) chart->clear();
            }
        }
        active_ = active;
        applyLayout();
    }
    void setScale(float scale) {
        scale = std::clamp(scale, 0.5f, 2.0f);
        if (scale == scale_) return;
        scale_ = scale;
        applyLayout();
    }
    /// COMPLIANCE 模式只显示左右臂 position error：隐藏 MPC 与 ANG 列，缩窄卡片。
    void setCompactPositionOnly(bool compact) {
        if (compact == compact_position_only_) return;
        compact_position_only_ = compact;
        layout_pending_ = true;
        applyLayout();
    }
    void setArmTitle(bool dual) {
        const char* caption = dual ? "LEFT ARM" : "ARM";
        if (titles_[0]->getCaption() == caption) return;
        titles_[0]->setCaption(caption);
        layout_pending_ = true;
    }
    void clearHistory() {
        mpc_chart_->clear();
        for (auto& row : charts_) for (auto& chart : row) chart->clear();
    }
    void show() { overlay_->show(); }
    void hide() { overlay_->hide(); }
    void refreshLayout() {
        if (!layout_pending_) return;
        for (auto* text : texts_) text->_positionsOutOfDate();
        layout_pending_ = false;
    }
    void setRow(size_t row, double mm, double degrees, bool valid,
                const QString& status, const std::array<double, 4>& limits) {
        charts_[row][0]->update(mm, valid, limits[0], limits[1]);
        charts_[row][1]->update(degrees, valid, limits[2], limits[3]);
        setReading(values_[row][0], mm, valid, limits[0], limits[1]);
        setReading(values_[row][1], degrees, valid, limits[2], limits[3]);
        const std::string message = valid ? "" :
            status == "当前位姿已超时" ? "State timed out" :
            status == "参考坐标系不一致" ? "Frame mismatch" :
            status == "位姿数据无效" ? "Invalid pose" : "Waiting for poses";
        if (status_[row]->getCaption() != message) status_[row]->setCaption(message);
    }
    void setMpcTiming(double solve_ms, double period_ms, bool valid) {
        const bool overrun = valid && period_ms > 0 && solve_ms > period_ms;
        const double green = period_ms > 0 ? period_ms : 0;
        const double red = period_ms > 0 ? period_ms : 1;
        mpc_chart_->update(solve_ms, valid, green, red);
        setMpcReading(solve_ms, valid, period_ms);
        const std::string message = !valid ? "Waiting for timing" : overrun ? "OVER PERIOD" : "OK";
        if (mpc_status_->getCaption() != message) mpc_status_->setCaption(message);
    }
private:
    void createMaterial(const std::string& suffix, const Ogre::ColourValue& color) {
        auto material = Ogre::MaterialManager::getSingleton().create(
            name_+"/"+suffix, Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);
        auto* pass = material->getTechnique(0)->getPass(0);
        pass->setLightingEnabled(false);
        pass->setDepthCheckEnabled(false);
        pass->setDepthWriteEnabled(false);
        pass->setSceneBlending(Ogre::SBT_TRANSPARENT_ALPHA);
        auto* unit = pass->createTextureUnitState();
        unit->setColourOperationEx(Ogre::LBX_SOURCE1, Ogre::LBS_MANUAL, Ogre::LBS_CURRENT, color);
        unit->setAlphaOperation(Ogre::LBX_SOURCE1, Ogre::LBS_MANUAL, Ogre::LBS_CURRENT, color.a);
        materials_.push_back(material);
    }
    static Ogre::ColourValue muted() { return Ogre::ColourValue(0.72f, 0.76f, 0.81f, 1); }
    Ogre::TextAreaOverlayElement* addText(const std::string& caption, float x, float y,
                                         float height, const Ogre::ColourValue& color) {
        auto* text = static_cast<Ogre::TextAreaOverlayElement*>(
            Ogre::OverlayManager::getSingleton().createOverlayElement(
                "TextArea", name_+"/text"+std::to_string(texts_.size())));
        texts_.push_back(text);
        text->initialise();
        text->setMetricsMode(Ogre::GMM_PIXELS);
        text->setPosition(x, y);
        text->setDimensions(170, height+2);
        text->setFontName(font_->getName());
        text->setCharHeight(height);
        text->setCaption(caption);
        text->setColour(color);
        text_parent_->addChild(text);
        return text;
    }
    void applyLayout() {
        const float s = scale_;
        const bool compact = compact_position_only_;
        const float card_w = (compact ? 194.f : 350.f) * s;
        const float card_h = 136.f * s;
        const float stride = 146.f * s;
        size_t visible = 0;

        mpc_card_->setDimensions(card_w, card_h);
        mpc_card_->setBorderSize(std::max(1.f, s));
        if (compact) {
            mpc_card_->hide();
        } else {
            mpc_card_->setPosition(0, stride * visible++);
            mpc_card_->show();
        }
        mpc_title_->setPosition(12.f * s, 8.f * s);
        mpc_title_->setCharHeight(24.f * s);
        mpc_title_->setDimensions(170.f * s, 24.f * s + 2);
        mpc_chart_->setLayout(12.f * s, 38.f * s, s);
        mpc_value_->setPosition(12.f * s, 38.f * s);
        mpc_value_->setDimensions(170.f * s, 46.f * s + 2);
        mpc_unit_->setPosition(12.f * s, 86.f * s);
        mpc_unit_->setCharHeight(20.f * s);
        mpc_unit_->setDimensions(170.f * s, 20.f * s + 2);
        mpc_status_->setPosition(12.f * s, 112.f * s);
        mpc_status_->setCharHeight(16.f * s);
        mpc_status_->setDimensions(card_w - 24.f * s, 16.f * s + 2);

        for (size_t row = 0; row < cards_.size(); ++row) {
            cards_[row]->setDimensions(card_w, card_h);
            cards_[row]->setBorderSize(std::max(1.f, s));
            if (active_[row]) {
                cards_[row]->setPosition(0, stride * visible++);
                cards_[row]->show();
            } else {
                cards_[row]->hide();
            }
            titles_[row]->setPosition(12.f * s, 8.f * s);
            titles_[row]->setCharHeight(24.f * s);
            titles_[row]->setDimensions(170.f * s, 24.f * s + 2);
            for (size_t col = 0; col < 2; ++col) {
                const bool col_visible = !(compact && col == 1);
                const float x = (12.f + col * 174.f) * s;
                charts_[row][col]->setLayout(x, 38.f * s, s);
                charts_[row][col]->setVisible(col_visible);
                values_[row][col]->setPosition(x, 38.f * s);
                values_[row][col]->setDimensions(170.f * s, 46.f * s + 2);
                units_[row][col]->setPosition(x, 86.f * s);
                units_[row][col]->setCharHeight(20.f * s);
                units_[row][col]->setDimensions(170.f * s, 20.f * s + 2);
                if (col_visible) {
                    values_[row][col]->show();
                    units_[row][col]->show();
                } else {
                    values_[row][col]->hide();
                    units_[row][col]->hide();
                }
            }
            status_[row]->setPosition(12.f * s, 112.f * s);
            status_[row]->setCharHeight(16.f * s);
            status_[row]->setDimensions(card_w - 24.f * s, 16.f * s + 2);
        }
        const float height = visible ? (visible - 1) * stride + card_h : 0.f;
        panel_->setPosition(-(card_w + 16.f * s), 16.f * s);
        panel_->setDimensions(card_w, height);
        layout_pending_ = true;
    }
    void setReading(Ogre::TextAreaOverlayElement* text, double value, bool valid,
                    double green, double red) {
        valid = valid && std::isfinite(value) && value >= 0 &&
                std::isfinite(green) && std::isfinite(red) && green >= 0 && red > green;
        const auto caption = valid ? QString::number(value, 'f', 2).toStdString() : "--";
        const auto color = !valid ? muted() : value <= green ? Ogre::ColourValue(0.22, 0.72, 0.46) :
            value >= red ? Ogre::ColourValue(0.90, 0.34, 0.40) : Ogre::ColourValue(0.86, 0.63, 0.22);
        if (text->getCaption() != caption) text->setCaption(caption);
        if (text->getColour() != color) text->setColour(color);
        const float height = (caption.size() > 7 ? 32.f : 46.f) * scale_;
        if (text->getCharHeight() != height) text->setCharHeight(height);
    }
    void setMpcReading(double solve_ms, bool valid, double period_ms) {
        valid = valid && std::isfinite(solve_ms) && solve_ms >= 0;
        const auto caption = valid ? QString::number(solve_ms, 'f', 2).toStdString() : "--";
        Ogre::ColourValue color = muted();
        if (valid) {
            if (period_ms > 0 && solve_ms > period_ms) {
                color = Ogre::ColourValue(0.90, 0.34, 0.40);
            } else {
                color = Ogre::ColourValue(0.22, 0.72, 0.46);
            }
        }
        if (mpc_value_->getCaption() != caption) mpc_value_->setCaption(caption);
        if (mpc_value_->getColour() != color) mpc_value_->setColour(color);
        const float height = (caption.size() > 7 ? 32.f : 46.f) * scale_;
        if (mpc_value_->getCharHeight() != height) mpc_value_->setCharHeight(height);
    }
    std::array<std::array<std::unique_ptr<ErrorSparkline>, 2>, kRowCount> charts_{};
    std::unique_ptr<ErrorSparkline> mpc_chart_;
    std::array<bool, kRowCount> active_{};
    float scale_{1};
    bool compact_position_only_{false};
    bool layout_pending_{true};
    std::string name_;
    Ogre::Overlay* overlay_{};
    Ogre::OverlayContainer* panel_{};
    Ogre::FontPtr font_;
    std::vector<Ogre::MaterialPtr> materials_;
    Ogre::BorderPanelOverlayElement* mpc_card_{};
    std::array<Ogre::BorderPanelOverlayElement*, kRowCount> cards_{};
    Ogre::OverlayContainer* text_parent_{};
    std::vector<Ogre::TextAreaOverlayElement*> texts_;
    Ogre::TextAreaOverlayElement* mpc_title_{};
    Ogre::TextAreaOverlayElement* mpc_value_{};
    Ogre::TextAreaOverlayElement* mpc_unit_{};
    Ogre::TextAreaOverlayElement* mpc_status_{};
    std::array<Ogre::TextAreaOverlayElement*, kRowCount> titles_{};
    std::array<std::array<Ogre::TextAreaOverlayElement*, 2>, kRowCount> values_{};
    std::array<std::array<Ogre::TextAreaOverlayElement*, 2>, kRowCount> units_{};
    std::array<Ogre::TextAreaOverlayElement*, kRowCount> status_{};
};
}
