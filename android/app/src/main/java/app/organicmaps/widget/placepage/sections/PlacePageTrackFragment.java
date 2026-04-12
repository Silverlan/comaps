package app.organicmaps.widget.placepage.sections;

import android.os.Bundle;
import android.view.LayoutInflater;
import android.view.View;
import android.view.ViewGroup;
import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import androidx.fragment.app.Fragment;
import androidx.lifecycle.Observer;
import androidx.lifecycle.ViewModelProvider;
import app.organicmaps.MwmActivity;
import app.organicmaps.R;
import app.organicmaps.sdk.Framework;
import app.organicmaps.sdk.routing.RoutingController;
import app.organicmaps.sdk.bookmarks.data.BookmarkManager;
import app.organicmaps.sdk.bookmarks.data.ElevationInfo;
import app.organicmaps.sdk.bookmarks.data.MapObject;
import app.organicmaps.sdk.bookmarks.data.Track;
import app.organicmaps.util.UiUtils;
import app.organicmaps.widget.placepage.ElevationProfileViewRenderer;
import app.organicmaps.widget.placepage.PlacePageStateListener;
import app.organicmaps.widget.placepage.PlacePageViewModel;

public class PlacePageTrackFragment extends Fragment
    implements PlacePageStateListener, Observer<MapObject>, BookmarkManager.OnElevationActivePointChangedListener,
               BookmarkManager.OnElevationCurrentPositionChangedListener
{
  private PlacePageViewModel mViewModel;
  @Nullable
  private Track mTrack;
  private ElevationProfileViewRenderer mElevationProfileViewRenderer;
  private View mFrame;
  private View mElevationProfileView;
  private View mNavigateButton;
  private View mDirectionPickerLayout;
  private View mNavigateHintText;
  private boolean mTrackReversed = false;
  private double[] mTrackEndpoints = null;

  @Nullable
  @Override
  public View onCreateView(@NonNull LayoutInflater inflater, @Nullable ViewGroup container,
                           @Nullable Bundle savedInstanceState)
  {
    mViewModel = new ViewModelProvider(requireActivity()).get(PlacePageViewModel.class);
    return inflater.inflate(R.layout.placepage_track_fragment, container, false);
  }

  @Override
  public void onViewCreated(@NonNull View view, @Nullable Bundle savedInstanceState)
  {
    super.onViewCreated(view, savedInstanceState);
    mElevationProfileViewRenderer = new ElevationProfileViewRenderer();

    mFrame = view;
    mElevationProfileView = mFrame.findViewById(R.id.elevation_profile);
    mElevationProfileViewRenderer.initialize(mElevationProfileView);
    mNavigateButton = mFrame.findViewById(R.id.btn_navigate_track);
    mNavigateButton.setOnClickListener(v -> {
      if (mTrack != null)
        enterDirectionPickerMode();
    });

    mDirectionPickerLayout = mFrame.findViewById(R.id.layout_direction_picker);
    mNavigateHintText = mFrame.findViewById(R.id.text_navigate_hint);
    mFrame.findViewById(R.id.btn_swap_direction).setOnClickListener(v -> {
      mTrackReversed = !mTrackReversed;
      zoomToCurrentDestination();
    });
    mFrame.findViewById(R.id.btn_confirm_direction).setOnClickListener(v -> {
      exitDirectionPickerMode();
      startTrackNavigation();
    });
  }

  @Override
  public void onStart()
  {
    super.onStart();
    BookmarkManager.INSTANCE.setElevationActivePointChangedListener(this);
    BookmarkManager.INSTANCE.setElevationCurrentPositionChangedListener(this);
    mViewModel.getMapObject().observe(requireActivity(), this);
  }

  @Override
  public void onStop()
  {
    super.onStop();
    BookmarkManager.INSTANCE.setElevationActivePointChangedListener(null);
    BookmarkManager.INSTANCE.setElevationCurrentPositionChangedListener(null);
    mViewModel.getMapObject().removeObserver(this);
    exitDirectionPickerMode();
  }

  @Override
  public void onDestroy()
  {
    super.onDestroy();
  }

  private void enterDirectionPickerMode()
  {
    mTrackReversed = false;
    double[] endpoints = Framework.nativeGetTrackEndpoints(mTrack.getTrackId());
    if (endpoints == null)
      return;

    // Store endpoints for swap/confirm
    mTrackEndpoints = endpoints;

    // Switch UI: hide navigate button, show hint + swap+confirm
    mNavigateButton.setVisibility(android.view.View.GONE);
    mNavigateHintText.setVisibility(android.view.View.VISIBLE);
    mDirectionPickerLayout.setVisibility(android.view.View.VISIBLE);

    // Zoom map to current destination end — post delayed so the place page
    // UI has finished updating before we move the map camera.
    mFrame.postDelayed(this::zoomToCurrentDestination, 300);
  }

  private void zoomToCurrentDestination()
  {
    if (mTrackEndpoints == null)
      return;
    double destLat = mTrackReversed ? mTrackEndpoints[0] : mTrackEndpoints[2];
    double destLon = mTrackReversed ? mTrackEndpoints[1] : mTrackEndpoints[3];
    Framework.nativeZoomToPoint(destLat, destLon, 14, true);
  }

  private void exitDirectionPickerMode()
  {
    mDirectionPickerLayout.setVisibility(android.view.View.GONE);
    mNavigateHintText.setVisibility(android.view.View.GONE);
    mNavigateButton.setVisibility(android.view.View.VISIBLE);
    mTrackEndpoints = null;
  }

  private void startTrackNavigation()
  {
    final long trackId = mTrack.getTrackId();
    Framework.nativeBuildRouteFromTrack(trackId, mTrackReversed);
    RoutingController.get().buildRouteFromTrack();
    if (requireActivity() instanceof MwmActivity)
      ((MwmActivity) requireActivity()).closePlacePage();
    // Delay zoom so the place page close animation finishes first.
    mFrame.postDelayed(() -> Framework.nativeShowTrackOnMap(trackId), 400);
  }

  @Override
  public void onChanged(@Nullable MapObject mapObject)
  {
    // MapObject could be something else than a Track if the user already has the place page
    // opened and clicks on a non-Track POI.
    // This callback would be called before the fragment had time to be destroyed
    if (mapObject == null || !mapObject.isTrack())
      return;

    Track track = (Track) mapObject;
    if (track.getElevationInfo() != null)
    {
      if (mTrack == null || mTrack.getTrackId() != track.getTrackId())
      {
        mElevationProfileViewRenderer.render(track);
        UiUtils.show(mElevationProfileView);
      }
    }
    else
      UiUtils.hide(mElevationProfileView);
    mTrack = track;
  }

  @Override
  public void onElevationActivePointChanged()
  {
    if (mTrack == null)
      return;
    mElevationProfileViewRenderer.onChartElevationActivePointChanged();
    ElevationInfo.Point point = BookmarkManager.INSTANCE.getElevationActivePointCoordinates(mTrack.getTrackId());
    mTrack.setLat(point.getLatitude());
    mTrack.setLon(point.getLongitude());
  }

  @Override
  public void onCurrentPositionChanged()
  {
    mElevationProfileViewRenderer.onChartCurrentPositionChanged();
  }
}
