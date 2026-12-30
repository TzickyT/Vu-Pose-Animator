import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock,patch
from PIL import Image
from photo_slots import SLOT_ORDER,next_empty_slot,slot_index,enable_file_drops
from photo_multiview_ui import make_photo_app

class PhotoSlotTests(unittest.TestCase):
    def app(self):
        class Base:pass
        a=object.__new__(make_photo_app(Base));a.views=[];a.active=-1
        for name in ('stash','invalidate','restore_settings','refresh_choices','mode_changed','status','mode'):
            setattr(a,name,Mock())
        return a

    def test_uploads_assign_four_views_and_camera_angles(self):
        a=self.app()
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'image with spaces.png';Image.new('RGB',(90,140)).save(p)
            for name in SLOT_ORDER:
                self.assertEqual(next_empty_slot(a.views),name)
                self.assertTrue(a.upload_slot(name,str(p)))
            self.assertIsNone(next_empty_slot(a.views))
            self.assertEqual([v['name'] for v in a.views],['Front','Back','Left','Right'])
            self.assertEqual([v['yaw'] for v in a.views],[0,180,90,-90])
            self.assertTrue(all(v['width']==90 and v['height']==140 for v in a.views))

    def test_replacing_one_slot_clears_only_its_fit_data(self):
        a=self.app()
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'p.png';Image.new('RGB',(10,10)).save(p)
            a.upload_slot('Front',str(p));a.upload_slot('Left',str(p))
            left=a.views[1];a.views[0]['points']=[{'old':1}];a.views[0]['projection']=[[1]]
            a.upload_slot('Front',str(p))
            self.assertEqual(len(a.views),2);self.assertIs(a.views[1],left)
            self.assertIsNone(a.views[0]['points']);self.assertNotIn('projection',a.views[0])
            self.assertEqual(a.active,0);a.invalidate.assert_called()

    def test_invalid_upload_does_not_replace_existing_photo(self):
        a=self.app();old=dict(name='Front',path='keep.png');a.views=[old]
        with patch('photo_multiview_ui.messagebox.showerror'):
            self.assertFalse(a.upload_slot('Front','missing-file-for-test.png'))
        self.assertIs(a.views[0],old);a.stash.assert_not_called();a.invalidate.assert_not_called()

    def test_general_upload_uses_next_empty_slot(self):
        a=self.app();a.mode.get.return_value='Multiple views';a.views=[dict(name='Front'),dict(name='Back')]
        a.upload_slot=Mock();a.open_photo();a.upload_slot.assert_called_once_with('Left')

    def test_drop_uses_tcl_file_list_and_requested_slot(self):
        owner=Mock();owner.tk.splitlist.return_value=('C:/photos/person front.png',)
        target=Mock();callback=Mock(return_value=True)
        module=SimpleNamespace(TkinterDnD=SimpleNamespace(require=Mock()),DND_FILES='DND_Files')
        with patch.dict('sys.modules',{'tkinterdnd2':module}):
            self.assertTrue(enable_file_drops(owner,[(target,'Back')],callback))
        drop=target.dnd_bind.call_args.args[1]
        self.assertEqual(drop(SimpleNamespace(data='{C:/photos/person front.png}')),'copy')
        callback.assert_called_once_with('Back','C:/photos/person front.png')
        owner.tk.splitlist.return_value=('one.png','two.png')
        self.assertEqual(drop(SimpleNamespace(data='one.png two.png')),'refuse_drop')
        self.assertEqual(callback.call_count,1)

    def test_missing_drop_extension_leaves_upload_available(self):
        with patch.dict('sys.modules',{'tkinterdnd2':None}):
            self.assertFalse(enable_file_drops(Mock(),[],Mock()))

if __name__=='__main__':unittest.main()
