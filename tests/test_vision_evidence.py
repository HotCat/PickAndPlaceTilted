"""Failure artifacts and match diagnostics without camera or robot access."""
import json
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from pcbvision.vision_evidence import save_failure
from pcbvision.registration import SIFTReference


def test_failure_artifacts_preserve_native_pixels_and_metadata(tmp_path):
    frame = np.arange(600, dtype=np.uint8).reshape(20, 30)
    metadata = dict(stage='secondary', profile='H89A', error='weak consensus',
                    capture_metadata={'parameters': {'exposure': {'value': 3949.81}}})
    folder = save_failure(frame, metadata, root=tmp_path)
    np.testing.assert_array_equal(cv2.imread(str(folder/'native.png'), cv2.IMREAD_UNCHANGED), frame)
    saved = json.loads((folder/'diagnostics.json').read_text())
    assert saved['native_size'] == [30, 20] and saved['error'] == 'weak consensus'
    assert saved['capture_metadata'] == metadata['capture_metadata']
    assert save_failure(frame, metadata, root=tmp_path) != folder


@pytest.mark.parametrize('matches,inliers,accept', [(20,9,False),(30,10,False),(25,10,True)])
def test_sift_consensus_counts_are_reported_without_changing_gate(monkeypatch,matches,inliers,accept):
    points = np.column_stack((np.arange(matches), np.arange(matches) % 2)).astype('float32')
    reference = SIFTReference(points, np.zeros((matches,128), 'float32'),
        np.array([[1.,0.,0.],[0.,1.,0.]]), np.empty((0,2)), np.array([40.,20.]))
    monkeypatch.setattr(reference, 'validate_board', lambda board: None)
    features = [SimpleNamespace(pt=tuple(p)) for p in points]
    monkeypatch.setattr(cv2, 'SIFT_create', lambda **kw: SimpleNamespace(
        detectAndCompute=lambda *a: (features, reference.descriptors)))
    pairs = [[SimpleNamespace(queryIdx=i,trainIdx=i,distance=1.),
              SimpleNamespace(queryIdx=i,trainIdx=i,distance=10.)] for i in range(matches)]
    monkeypatch.setattr(cv2,'BFMatcher',lambda:SimpleNamespace(knnMatch=lambda *a,**kw:pairs))
    mask = np.zeros((matches,1),np.uint8);mask[:inliers]=1
    monkeypatch.setattr(cv2,'estimateAffinePartial2D',lambda *a,**kw:(reference.cad_to_reference,mask))
    board = SimpleNamespace(outline=[np.array([[0.,0.],[40.,20.]])])
    if accept:
        _,info = reference.estimate(np.zeros((100,100),np.uint8),board,min_coverage=0.)
        assert info['sift_inlier_ratio'] == .4
    else:
        with pytest.raises(ValueError,match=f'{inliers}/{matches} inliers.*10 inliers and 40.0%'):
            reference.estimate(np.zeros((100,100),np.uint8),board,min_coverage=0.)
