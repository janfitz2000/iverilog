/*
 * Copyright (c) 2000-2026 Stephen Williams (steve@icarus.com)
 *
 *    This source code is free software; you can redistribute it
 *    and/or modify it in source code form under the terms of the GNU
 *    General Public License as published by the Free Software
 *    Foundation; either version 2 of the License, or (at your option)
 *    any later version.
 *
 *    This program is distributed in the hope that it will be useful,
 *    but WITHOUT ANY WARRANTY; without even the implied warranty of
 *    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *    GNU General Public License for more details.
 *
 *    You should have received a copy of the GNU General Public License
 *    along with this program; if not, write to the Free Software
 *    Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301, USA.
 */

# include "config.h"

# include  <iostream>

# include  "netlist.h"
# include  <sstream>
# include  <cstring>
# include  <string>
# include  <typeinfo>
# include  <cstdlib>
# include  "ivl_alloc.h"

using namespace std;

void Nexus::connect(Link&r)
{
      Nexus*r_nexus = r.nexus_;
      if (this == r_nexus)
	    return;

      delete[] name_;
      name_ = 0;

	// Special case: This nexus is empty. Simply adopt all the
	// links of the other nexus and delete the old nexus.
      if (head_ == 0) {
	    if (r_nexus == 0) {
		  head_ = &r;
		  tail_ = &r;
		  count_ = 1;
		  r.prev_ = 0;
		  r.next_ = 0;
		  r.nexus_ = this;
		  driven_ = NO_GUESS;
	    } else {
		  driven_ = r_nexus->driven_;
		  head_ = r_nexus->head_;
		  tail_ = r_nexus->tail_;
		  count_ = r_nexus->count_;
		  for (Link*cur = head_ ; cur ; cur = cur->next_)
			cur->nexus_ = this;
		  r_nexus->head_ = 0;
		  r_nexus->tail_ = 0;
		  r_nexus->count_ = 0;
		  delete r_nexus;
	    }
	    return;
      }

	// Special case: The Link is unconnected. Append at tail in O(1).
      if (r_nexus == 0) {
	    if (r.get_dir() != Link::INPUT)
		  driven_ = NO_GUESS;

	    r.prev_ = tail_;
	    r.next_ = 0;
	    r.nexus_ = this;
	    tail_->next_ = &r;
	    tail_ = &r;
	    count_ += 1;
	    return;
      }

      if (r_nexus->driven_ != Vz)
	    driven_ = NO_GUESS;

	// Splice r_nexus onto the end of this nexus and update owners.
      tail_->next_ = r_nexus->head_;
      r_nexus->head_->prev_ = tail_;
      tail_ = r_nexus->tail_;
      count_ += r_nexus->count_;
      for (Link*cur = r_nexus->head_ ; cur ; cur = cur->next_)
	    cur->nexus_ = this;

      r_nexus->head_ = 0;
      r_nexus->tail_ = 0;
      r_nexus->count_ = 0;
      delete r_nexus;
}

void connect(Link&l, Link&r)
{
      assert(&l != &r);
      if (l.nexus_ && r.nexus_) {
	    if (l.nexus_ == r.nexus_)
		  return;
	      // Small-to-large merge keeps total owner updates O(N log N).
	    if (l.nexus_->count_ >= r.nexus_->count_)
		  l.nexus_->connect(r);
	    else
		  r.nexus_->connect(l);
      } else if (l.nexus_) {
	    l.nexus_->connect(r);
      } else if (r.nexus_) {
	    r.nexus_->connect(l);
      } else {
	    Nexus*tmp = new Nexus(l);
	    tmp->connect(r);
      }
}

Link::Link()
: dir_(PASSIVE), drive0_(IVL_DR_STRONG), drive1_(IVL_DR_STRONG),
  prev_(0), next_(0), nexus_(0)
{
      node_ = 0;
      pin_zero_ = true;
}

Link::~Link()
{
      if (nexus_) {
	    Nexus*tmp = nexus_;
	    tmp->unlink(this);
	    if (tmp->head_ == 0)
		  delete tmp;
      }
}

Nexus* Link::find_nexus_() const
{
      assert(nexus_);
      return nexus_;
}

Nexus* Link::nexus()
{
      if (nexus_ == 0) {
	    return new Nexus(*this);
      }

      return nexus_;
}

const Nexus* Link::nexus() const
{
      return nexus_;
}

void Link::set_dir(DIR d)
{
      dir_ = d;
}

Link::DIR Link::get_dir() const
{
      return dir_;
}

void Link::drivers_delays(const delay_exprs_t &delays)
{
      find_nexus_()->drivers_delays(delays);
}

void Link::drivers_drive(const drive_strength_t &drive_i)
{
      find_nexus_()->drivers_drive(drive_i);
}


void Link::drive(const drive_strength_t &drive_i)
{
      drive0_ = drive_i.drive0;
      drive1_ = drive_i.drive1;
}

drive_strength_t Link::drive() const
{
      return drive_strength_t(drive0_, drive1_);
}

ivl_drive_t Link::drive0() const
{
      return drive0_;
}

ivl_drive_t Link::drive1() const
{
      return drive1_;
}

void Link::cur_link(NetPins*&net, unsigned &pin)
{
      net = get_obj();
      pin = get_pin();
}

void Link::cur_link(const NetPins*&net, unsigned &pin) const
{
      net = get_obj();
      pin = get_pin();
}

void Link::unlink()
{
      if (! is_linked())
	    return;

      find_nexus_()->unlink(this);
}

bool Link::is_equal(const Link&that) const
{
      return (get_obj() == that.get_obj()) && (get_pin() == that.get_pin());
}

bool Link::is_linked() const
{
      return next_ != 0 || prev_ != 0;
}

bool Link::is_linked(const Link&that) const
{
      if (this == &that)
	    return false;
      if (! this->is_linked() || ! that.is_linked())
	    return false;

      return nexus_ == that.nexus_;
}

Nexus::Nexus(Link&that)
{
      name_ = 0;
      driven_ = NO_GUESS;
      t_cookie_ = 0;

      if (that.nexus_ == 0) {
	    head_ = &that;
	    tail_ = &that;
	    count_ = 1;
	    that.prev_ = 0;
	    that.next_ = 0;
	    that.nexus_ = this;
	    driven_ = NO_GUESS;

      } else {
	    Nexus*tmp = that.nexus_;
	    head_ = tmp->head_;
	    tail_ = tmp->tail_;
	    count_ = tmp->count_;
	    driven_ = tmp->driven_;
	    name_ = tmp->name_;
	    for (Link*cur = head_ ; cur ; cur = cur->next_)
		  cur->nexus_ = this;

	    tmp->head_ = 0;
	    tmp->tail_ = 0;
	    tmp->count_ = 0;
	    tmp->name_ = 0;
	    delete tmp;
      }
}

Nexus::~Nexus()
{
      assert(head_ == 0 && tail_ == 0 && count_ == 0);
      delete[] name_;
}

bool Nexus::assign_lval() const
{
      for (const Link*cur = first_nlink() ; cur ; cur = cur->next_nlink()) {

	    const NetPins*obj;
	    unsigned pin;
	    cur->cur_link(obj, pin);
	    const NetNet*net = dynamic_cast<const NetNet*> (obj);
	    if (net == 0)
		  continue;

	    if (net->peek_lref() > 0)
		  return true;
      }

      return false;
}

void Nexus::count_io(unsigned&inp, unsigned&out) const
{
      for (const Link*cur = first_nlink() ;  cur ; cur = cur->next_nlink()) {
	    switch (cur->get_dir()) {
		case Link::INPUT:
		  inp += 1;
		  break;
		case Link::OUTPUT:
		  out += 1;
		  break;
		default:
		  break;
	    }
      }
}

bool Nexus::has_floating_input() const
{
      bool found_input = false;
      for (const Link*cur = first_nlink() ;  cur ; cur = cur->next_nlink()) {
	    if (cur->get_dir() == Link::OUTPUT)
		  return false;

	    if (cur->get_dir() == Link::INPUT)
		  found_input = true;
      }

      return found_input;
}

bool Nexus::drivers_present() const
{
      for (const Link*cur = first_nlink() ;  cur ; cur = cur->next_nlink()) {
	    if (cur->get_dir() == Link::OUTPUT)
		  return true;

	    if (cur->get_dir() == Link::INPUT)
		  continue;

	      // Must be PASSIVE, so if it is some kind of net, see if
	      // it is the sort that might drive the nexus. Note that
	      // supply0/1 and tri0/1 nets are classified as OUTPUT.
	    const NetPins*obj;
	    unsigned pin;
	    cur->cur_link(obj, pin);
	    if (const NetNet*net = dynamic_cast<const NetNet*>(obj))
		  switch (net->type()) {
		      case NetNet::WAND:
		      case NetNet::WOR:
		      case NetNet::TRIAND:
		      case NetNet::TRIOR:
		      case NetNet::REG:
			return true;
		      default:
			break;
		  }
      }

      return false;
}

void Nexus::drivers_delays(const delay_exprs_t &delays)
{
      for (Link*cur = first_nlink() ; cur ; cur = cur->next_nlink()) {
	    if (cur->get_dir() != Link::OUTPUT)
		  continue;

	    NetObj*obj = dynamic_cast<NetObj*>(cur->get_obj());
	    if (obj == 0)
		  continue;

	    obj->delay_times(delays);
      }
}

void Nexus::drivers_drive(const drive_strength_t &drive)
{
      for (Link*cur = first_nlink() ; cur ; cur = cur->next_nlink()) {
	    if (cur->get_dir() != Link::OUTPUT)
		  continue;

	    cur->drive(drive);
      }
}

void Nexus::unlink(Link*that)
{
      delete[] name_;
      name_ = 0;

      assert(that);
      assert(that->nexus_ == this);

      if (that->prev_)
	    that->prev_->next_ = that->next_;
      else
	    head_ = that->next_;

      if (that->next_)
	    that->next_->prev_ = that->prev_;
      else
	    tail_ = that->prev_;

      count_ -= 1;

	// If the nexus is now empty or the removed link was a driver,
	// cancel the cached driven value guess.
      if (head_ == 0 || that->get_dir() != Link::INPUT)
	    driven_ = NO_GUESS;

      that->prev_ = 0;
      that->next_ = 0;
      that->nexus_ = 0;
}

Link* Nexus::first_nlink()
{
      return head_;
}

const Link* Nexus::first_nlink() const
{
      return head_;
}

void Nexus::t_cookie(ivl_nexus_t val) const
{
      assert(val && !t_cookie_);
      t_cookie_ = val;
}

unsigned Nexus::vector_width() const
{
      for (const Link*cur = first_nlink() ; cur ; cur = cur->next_nlink()) {
	    const NetNet*sig = dynamic_cast<const NetNet*>(cur->get_obj());
	    if (sig == 0)
		  continue;

	    return sig->vector_width();
      }

      return 0;
}

NetNet* Nexus::pick_any_net()
{
      for (Link*cur = first_nlink() ; cur ; cur = cur->next_nlink()) {
	    NetNet*sig = dynamic_cast<NetNet*>(cur->get_obj());
	    if (sig != 0)
		  return sig;
      }

      return 0;
}

NetNode* Nexus::pick_any_node()
{
      for (Link*cur = first_nlink() ; cur ; cur = cur->next_nlink()) {
	    NetNode*node = dynamic_cast<NetNode*>(cur->get_obj());
	    if (node != 0)
		  return node;
      }

      return 0;
}

const char* Nexus::name() const
{
      if (name_)
	    return name_;

      const NetNet*sig = 0;
      unsigned pin = 0;
      for (const Link*cur = first_nlink()
		 ;  cur  ;  cur = cur->next_nlink()) {

	    const NetNet*cursig = dynamic_cast<const NetNet*>(cur->get_obj());
	    if (cursig == 0)
		  continue;

	    if (sig == 0) {
		  sig = cursig;
		  pin = cur->get_pin();
		  continue;
	    }

	    if ((cursig->pin_count() == 1) && (sig->pin_count() > 1))
		  continue;

	    if ((cursig->pin_count() > 1) && (sig->pin_count() == 1)) {
		  sig = cursig;
		  pin = cur->get_pin();
		  continue;
	    }

	    if (cursig->local_flag() && !sig->local_flag())
		  continue;

	    if (cursig->name() < sig->name())
		  continue;

	    sig = cursig;
	    pin = cur->get_pin();
      }

      if (sig == 0) {
	    const Link*lnk = first_nlink();
	    const NetObj*obj = dynamic_cast<const NetObj*>(lnk->get_obj());
	    pin = lnk->get_pin();
	    cerr << "internal error: No signal for nexus of "
		 << obj->name() << " pin " << pin
		 << " type=" << typeid(*obj).name() << "?" << endl;

	    ostringstream tmp;
	    tmp << "nex=" << this << ends;
	    const string tmps = tmp.str();
	    name_ = new char[strlen(tmps.c_str()) + 1];
	    strcpy(name_, tmps.c_str());
      } else {
	    assert(sig);
	    ostringstream tmp;
	    tmp << scope_path(sig->scope()) << "." << sig->name();
	    if (sig->pin_count() > 1)
		  tmp << "<" << pin << ">";
	    tmp << ends;

	    const string tmps = tmp.str();
	    name_ = new char[strlen(tmps.c_str()) + 1];
	    strcpy(name_, tmps.c_str());
      }

      return name_;
}


NexusSet::NexusSet(bool track_static_parts)
: track_static_parts_(track_static_parts)
{
}

NexusSet::~NexusSet()
{
      for (size_t idx = 0 ; idx < items_.size() ; idx += 1)
	    delete items_[idx];
}

size_t NexusSet::size() const
{
      return items_.size();
}

void NexusSet::add(Nexus*that, unsigned base, unsigned wid)
{
      assert(that);
      elem_t*cur = new elem_t(that, base, wid);

      if (items_.size() == 0) {
	    items_.resize(1);
	    items_[0] = cur;
	    return;
      }

      unsigned ptr = bsearch_(*cur);
      if (ptr < items_.size()) {
	    delete cur;
	    return;
      }

      assert(ptr == items_.size());

      items_.push_back(cur);
}

void NexusSet::add(const NexusSet&that)
{
      for (size_t idx = 0 ;  idx < that.items_.size() ;  idx += 1)
	    add(that.items_[idx]->lnk.nexus(), that.items_[idx]->base, that.items_[idx]->wid);
}

void NexusSet::rem_(const NexusSet::elem_t*that)
{
      if (items_.empty())
	    return;

      unsigned ptr = bsearch_(*that);
      if (ptr >= items_.size())
	    return;

      if (items_.size() == 1) {
	    delete items_[0];
	    items_.clear();
	    return;
      }

      delete items_[ptr];
      for (unsigned idx = ptr ;  idx < (items_.size()-1) ;  idx += 1)
	    items_[idx] = items_[idx+1];

      items_.pop_back();
}

// Removing a static write can leave a read on either side of it.
void NexusSet::subtract_(const elem_t&part)
{
      for (size_t idx = items_.size() ; idx > 0 ; --idx) {
	    elem_t*cur = items_[idx-1];
	    if (!cur->lnk.is_linked(part.lnk)) continue;

	    unsigned end = cur->base + cur->wid;
	    unsigned limit = part.base + part.wid;
	    if (limit <= cur->base || end <= part.base) continue;

	      // Reinsert through add() so a nested block that already
	      // contributed the same slice does not add a second probe.
	    items_.erase(items_.begin() + (idx - 1));
	    if (cur->base < part.base)
		  add(cur->lnk.nexus(), cur->base, part.base - cur->base);
	    if (limit < end)
		  add(cur->lnk.nexus(), limit, end - limit);
	    delete cur;
      }
}

void NexusSet::rem(const NexusSet&that)
{
      for (size_t idx = 0 ;  idx < that.items_.size() ;  idx += 1) {
	    if (that.track_static_parts())
		  subtract_(*that.items_[idx]);
	    else
		  rem_(that.items_[idx]);
      }
}

unsigned NexusSet::find_nexus(const NexusSet::elem_t&that) const
{
      return bsearch_(that);
}

NexusSet::elem_t& NexusSet::at (unsigned idx)
{
      assert(idx <  items_.size());
      return *items_[idx];
}

size_t NexusSet::bsearch_(const NexusSet::elem_t&that) const
{
      for (unsigned idx = 0 ;  idx < items_.size() ;  idx += 1) {
	    if (*items_[idx] == that)
		  return idx;
      }

      return items_.size();
}

bool NexusSet::elem_t::contains(const struct elem_t&that) const
{
      if (! lnk.is_linked(that.lnk))
	    return false;
      if (that.base < base)
	    return false;
      if ((that.base+that.wid) > (base+wid))
	    return false;

      return true;
}

bool NexusSet::contains_(const NexusSet::elem_t&that) const
{
      for (unsigned idx = 0 ; idx < items_.size() ; idx += 1) {
	    if (items_[idx]->contains(that))
		  return true;
      }
      return false;
}

bool NexusSet::contains(const NexusSet&that) const
{
      for (size_t idx = 0 ;  idx < that.items_.size() ;  idx += 1) {
	    if (! contains_(*that.items_[idx]))
		return false;
      }

      return true;
}

bool NexusSet::intersect(const NexusSet&that) const
{
      for (size_t idx = 0 ;  idx < that.items_.size() ;  idx += 1) {
	    size_t where = bsearch_(*that.items_[idx]);
	    if (where == items_.size())
		  continue;

	    return true;
      }

      return false;
}
