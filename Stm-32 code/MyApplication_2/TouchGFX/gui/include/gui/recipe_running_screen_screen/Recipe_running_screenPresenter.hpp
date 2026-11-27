#ifndef RECIPE_RUNNING_SCREENPRESENTER_HPP
#define RECIPE_RUNNING_SCREENPRESENTER_HPP

#include <gui/model/ModelListener.hpp>
#include <mvp/Presenter.hpp>

using namespace touchgfx;

class Recipe_running_screenView;

class Recipe_running_screenPresenter : public touchgfx::Presenter, public ModelListener
{
public:
    Recipe_running_screenPresenter(Recipe_running_screenView& v);

    /**
     * The activate function is called automatically when this screen is "switched in"
     * (ie. made active). Initialization logic can be placed here.
     */
    virtual void activate();

    /**
     * The deactivate function is called automatically when this screen is "switched out"
     * (ie. made inactive). Teardown functionality can be placed here.
     */
    virtual void deactivate();

    virtual ~Recipe_running_screenPresenter() {}

private:
    Recipe_running_screenPresenter();

    Recipe_running_screenView& view;
};

#endif // RECIPE_RUNNING_SCREENPRESENTER_HPP
